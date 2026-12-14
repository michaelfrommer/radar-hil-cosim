`timescale 1ns / 1ps

// =============================================================================
// File: tb_hil_cosim.v
// Description: Co-Simulation Testbench linking Project #3666 (radar_top_level)
//              and Project #3783 (emulator_top).
//              1. Configures Radar via 4-byte UART commands (40..60 deg scan).
//              2. Drives US-025 echo pulses to advance the Radar scanner FSM.
//              3. Feeds Radar servo_pwm_scan directly into Emulator scan_pwm.
//              4. Decodes Emulator UART1 TX ([0xFF][angle]) and verifies match.
// Standard: Verilog-2001
// =============================================================================
module tb_hil_cosim;

    `include "radar_defs.vh"

    // =========================================================================
    // 1. Clocks & Timing Constants
    // =========================================================================
    localparam integer CLK_PERIOD_NS = 20;   // 50 MHz
    localparam integer BAUD_CLKS     = 20;  // 115200 baud @ 50 MHz (matches emulator_top)

    // =========================================================================
    // 2. Signals
    // =========================================================================
    reg        clk;

    // Radar Top-Level (Project #3666)
    reg        radar_key0_rst_n;
    reg        radar_key1_btn_n;
    reg        radar_rx_serial;
    wire       radar_tx_serial;

    reg        board_b_ready;
    reg        board_b_valid;
    wire       board_a_ready;
    wire       board_a_valid;

    wire [1:0] radar_led;
    wire [3:0] radar_led_ctrl_status;
    wire [1:0] radar_led_uart;

    reg        us_echo_scan;
    reg        us_echo_track;
    wire       us_trigger_scan;
    wire       us_trigger_track;

    wire       servo_pwm_scan;
    wire       servo_pwm_track;

    // Emulator Top-Level (Project #3783)
    reg  [1:0] emu_key;
    reg  [9:0] emu_sw;              // SW[9] = 1 -> Reset active in emulator_top
    wire [9:0] emu_ledr;
    wire [7:0] emu_hex0, emu_hex1, emu_hex2, emu_hex3, emu_hex4, emu_hex5;
    reg        emu_rx_serial;
    wire       emu_tx_serial;

    integer    err_cnt;
    integer    emu_rx_count;
    reg [7:0]  emu_expected_angles [0:15];

    // =========================================================================
    // 3. Clock Generation (50 MHz)
    // =========================================================================
    initial begin
        clk = 1'b0;
        forever #(CLK_PERIOD_NS / 2) clk = ~clk;
    end

    // =========================================================================
    // 4. DUT 1: Radar Top Level (Project #3666)
    // =========================================================================
    radar_top_level u_radar (
        .clk              (clk),
        .key0_rst_n       (radar_key0_rst_n),
        .key1_btn_n       (radar_key1_btn_n),
        .iRx_serial       (radar_rx_serial),
        .o_Tx_Serial      (radar_tx_serial),
        .board_b_ready    (board_b_ready),
        .board_b_valid    (board_b_valid),
        .board_a_ready    (board_a_ready),
        .board_a_valid    (board_a_valid),
        .led              (radar_led),
        .led_ctrl_status  (radar_led_ctrl_status),
        .led_uart         (radar_led_uart),
        .us_echo_scan     (us_echo_scan),
        .us_echo_track    (us_echo_track),
        .us_trigger_scan  (us_trigger_scan),
        .us_trigger_track (us_trigger_track),
        .servo_pwm_scan   (servo_pwm_scan),
        .servo_pwm_track  (servo_pwm_track)
    );

    // Simulation Speed-Up Overrides (matching radar_top_level_new_tb)
    // NOTE: PWM_PERIOD_CLKS = 125_000 (2.5 ms) keeps high-time (50k..100k clks) intact
    // so emulator's pwm2angle measures exact degrees without 20ms dead-time!
    defparam u_radar.u_hw_reset.DEBOUNCE_CYCLES       = 20;
    defparam u_emulator.u_uart1.CLKS_PER_BIT = BAUD_CLKS;
    defparam u_radar.u_uart_ip.CLKS_PER_BIT           = BAUD_CLKS;
    defparam u_radar.u_uart_host.SYS_CLK_FREQ_HZ      = 50_000_00000;
    defparam u_radar.u_uart_host.TIMEOUT_MS           = 2;
    defparam u_radar.u_rx_led_stretch.HOLD            = 50;
    defparam u_radar.u_tx_led_stretch.HOLD            = 50;
    defparam u_radar.u_dual_servo.PWM_PERIOD_CLKS     = 75_000; // 2.5 ms (50k..100k clks high-time preserved)
    defparam u_radar.u_dual_servo.INIT_FLYBACK_CYCLES = 1;
    defparam u_radar.u_dual_servo.BOUND_TEST_CYCLES   = 4;
    defparam u_radar.u_scanner_sensor.REVERB_CLKS     = 2000;
    defparam u_radar.u_tracker_sensor.REVERB_CLKS     = 2000;
    defparam u_radar.u_core_manager.STUB_DUMMY_TARGET = 0;

    // =========================================================================
    // 5. DUT 2: Hardware Emulator Top Level (Project #3783)
    // =========================================================================
    emulator_top #(
        .LED_HOLD(500)
    ) u_emulator (
        .MAX10_CLK1_50 (clk),
        .KEY           (emu_key),
        .SW            (emu_sw),
        .LEDR          (emu_ledr),
        .HEX0          (emu_hex0),
        .HEX1          (emu_hex1),
        .HEX2          (emu_hex2),
        .HEX3          (emu_hex3),
        .HEX4          (emu_hex4),
        .HEX5          (emu_hex5),
        .iRx_serial    (emu_rx_serial),
        .o_Tx_Serial   (emu_tx_serial),
        .scan_pwm      (servo_pwm_scan) // Physical PWM link: Radar -> Emulator
    );

    // =========================================================================
    // 6. Helper Tasks: UART TX (PC -> Radar) & Acoustic Echo Response
    // =========================================================================
    task send_uart_byte;
        input [7:0] data_byte;
        integer bit_idx;
        begin
            @(posedge clk);
            radar_rx_serial <= 1'b0; // Start bit
            repeat (BAUD_CLKS) @(posedge clk);

            for (bit_idx = 0; bit_idx < 8; bit_idx = bit_idx + 1) begin
                radar_rx_serial <= data_byte[bit_idx];
                repeat (BAUD_CLKS) @(posedge clk);
            end

            radar_rx_serial <= 1'b1; // Stop bit
            repeat (BAUD_CLKS) @(posedge clk);
        end
    endtask

    task send_uart_cmd;
        input [7:0] opcode;
        input [7:0] target;
        input [7:0] payload;
        begin
            $display("[%0t ns] TB -> Radar UART CMD: OP=0x%02h TGT=0x%02h PAY=0x%02h",
                     $time, opcode, target, payload);
            send_uart_byte(SOF_BYTE);
            send_uart_byte(opcode);
            send_uart_byte(target);
            send_uart_byte(payload);
            repeat (6) @(posedge clk);
        end
    endtask

    // Responds to scanner trigger with ~30 cm echo and waits for servo step
    always @(negedge us_trigger_scan) begin
        repeat (10_000) @(posedge clk); // 200 us burst turnaround delay
        us_echo_scan <= 1'b1;
        repeat (87_000) @(posedge clk); // ~30 cm round-trip ToF
        us_echo_scan <= 1'b0;
    end

    // =========================================================================
    // 7. Monitor: Emulator UART1 TX Decoder ([0xFF][angle] @ 115200 8N1)
    //    Uses bit-period sampling (434 clks/bit) to avoid duplicate UART_top
    // =========================================================================
    reg [7:0] emu_byte;
    reg [7:0] emu_prev_byte;
    integer   b_idx;

    initial begin
        emu_prev_byte = 8'h00;
        emu_rx_count  = 0;
        forever begin
            @(negedge emu_tx_serial); // Start bit edge
            repeat (BAUD_CLKS + (BAUD_CLKS / 2)) @(posedge clk); // Center of Bit 0
            for (b_idx = 0; b_idx < 8; b_idx = b_idx + 1) begin
                emu_byte[b_idx] = emu_tx_serial;
                if (b_idx < 7) repeat (BAUD_CLKS) @(posedge clk);
            end
            repeat (BAUD_CLKS) @(posedge clk); // Stop bit

            if (emu_prev_byte == 8'hFF) begin
                $display("[%0t ns] Emulator UART1 TX -> Decoded Scanner Angle = %0d deg (expected %0d deg)",
                         $time, emu_byte, emu_expected_angles[emu_rx_count]);
                if (emu_byte !== emu_expected_angles[emu_rx_count]) begin
                    $display("[FAIL] Angle mismatch at step %0d: got %0d, expected %0d",
                             emu_rx_count, emu_byte, emu_expected_angles[emu_rx_count]);
                    err_cnt = err_cnt + 1;
                end
                emu_rx_count  = emu_rx_count + 1;
                emu_prev_byte = 8'h00;
            end else begin
                emu_prev_byte = emu_byte;
            end
        end
    end

    always @(posedge us_trigger_scan) begin
        $display("[%0t ns] Radar -> us_trigger_scan fired (curr_idx_scan=%0d)", $time, u_radar.curr_idx_scan);
        $fflush();
    end
    always @(posedge u_radar.meas_done_scan) begin
        $display("[%0t ns] Radar -> meas_done_scan asserted (dist_scan=%0d)", $time, u_radar.dist_scan);
        $fflush();
    end
    always @(u_radar.curr_idx_scan) begin
        $display("[%0t ns] Radar -> curr_idx_scan changed to %0d", $time, u_radar.curr_idx_scan);
        $fflush();
    end
    // =========================================================================
    // 8. Main Co-Simulation Sequence
    // =========================================================================
    initial begin
        $dumpfile("hil_cosim.vcd");
        // Debug monitors to see real-time progress in console
    

        err_cnt          = 0;
        radar_key0_rst_n = 1'b1;
        radar_key1_btn_n = 1'b1;
        radar_rx_serial  = 1'b1;
        board_b_ready    = 1'b1;
        board_b_valid    = 1'b0;
        us_echo_scan     = 1'b0;
        us_echo_track    = 1'b0;

        emu_key          = 2'b11;
        emu_sw           = 10'b10_0000_0000; // SW[9] = 1 (Emulator Reset)
        emu_rx_serial    = 1'b1;

        // Expected sequence of angles decoded by Emulator from Radar PWM:
        // idx 4 -> 40 deg, idx 5 -> 50 deg, idx 6 -> 60 deg
        emu_expected_angles[0] = 8'd40;
        emu_expected_angles[1] = 8'd50;
        emu_expected_angles[2] = 8'd60;

        // 1. Assert & release resets on both FPGAs
        $display("\n--- STEP 1: Resetting Radar & Emulator ---");
        radar_key0_rst_n = 1'b0;
        emu_sw[9]        = 1'b1;
        repeat (30) @(posedge clk);
        radar_key0_rst_n = 1'b1;
        emu_sw[9]        = 1'b0;
        repeat (30) @(posedge clk);

        // 2. Configure Radar Scan Sector (40..60 deg) and start MODE_SCAN_ONLY
        $display("\n--- STEP 2: Configuring Radar Sector (4..6) & Entering SCAN_ONLY ---");
        send_uart_cmd(CMD_SET_MIN_ANG, TGT_SERVO_SCAN, 8'd4);
        send_uart_cmd(CMD_SET_MAX_ANG, TGT_SERVO_SCAN, 8'd6);
        send_uart_cmd(CMD_SET_MODE,    TGT_MAIN_CTRL,  {6'd0, MODE_SCAN_ONLY});

        // 3. Wait until Emulator UART1 decodes all 3 angles (40 -> 50 -> 60 deg)
        //    with a watchdog timeout so simulation can never hang forever
        $display("\n--- STEP 3: Sweeping Scanner (40 -> 50 -> 60 deg) ---");
        fork : wait_for_angles
            begin
                wait (emu_rx_count == 3);
                repeat (10_000) @(posedge clk);
                disable wait_for_angles;
            end
            begin
                #200_000_000; // 200 ms simulation timeout guard
                $display("[TIMEOUT] Simulation exceeded 200 ms (emu_rx_count = %0d)", emu_rx_count);
                err_cnt = err_cnt + 1;
                disable wait_for_angles;
            end
        join

        // 4. Final Verification
        $display("\n====================================================");
        if (emu_rx_count < 3) begin
            $display("[FAIL] Expected 3 angle packets from Emulator UART1, got %0d", emu_rx_count);
            err_cnt = err_cnt + 1;
        end
        if (err_cnt == 0)
            $display("HIL CO-SIM PASSED! Radar UART -> PWM -> Emulator -> UART1 verified.");
        else
            $display("HIL CO-SIM COMPLETED WITH %0d ERROR(S)", err_cnt);
        $display("====================================================\n");
        $finish;
    end

endmodule