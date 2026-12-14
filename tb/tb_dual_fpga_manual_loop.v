`timescale 1ns / 1ps

module tb_dual_fpga_manual_loop;

    // =========================================================================
    // Parameters & Timing (50 MHz, 115200 baud)
    // =========================================================================
    localparam integer CLK_PERIOD_NS = 20;                // 50 MHz
    localparam integer CLK_FREQ_HZ   = 50_000_000;
    localparam integer BAUD          = 115_200;
    localparam integer CLKS_PER_BIT  = CLK_FREQ_HZ / BAUD; // 434
    localparam integer BIT_PERIOD_NS = CLKS_PER_BIT * CLK_PERIOD_NS; // 8680 ns

    // Radar RX Protocol Constants (4-byte frame: [SOF, OPCODE, TARGET, PAYLOAD])
    localparam [7:0] SOF_BYTE         = 8'hAA;
    localparam [7:0] CMD_SET_MODE     = 8'h01;
    localparam [7:0] CMD_SET_MAN_ANG  = 8'h04;
    localparam [7:0] TGT_SERVO_SCAN   = 8'h01;
    localparam [7:0] TGT_ALL_SYS      = 8'hFF;
    localparam [7:0] MODE_IDLE        = 8'h00;
    localparam [7:0] MODE_MANUAL_TEST = 8'h03;

    // Emulator TX Protocol Constants ([ID, ANGLE])
    localparam [7:0] EMU_ID_SCAN      = 8'hFF;

    // =========================================================================
    // Clock & Interconnect Signals
    // =========================================================================
    reg clk = 1'b0;
    always #(CLK_PERIOD_NS / 2) clk = ~clk;

    // Board A: Radar Top Level (Project #3666)
    reg        radar_key0_rst_n;   // KEY[0]: active-low reset
    reg        radar_key1;
    wire       pc_to_radar_serial; // Driven by TB uart_tx
    wire       radar_to_pc_serial;
    wire       scan_pwm_wire;
    wire       track_pwm_wire;
    wire [1:0] radar_led;
    wire [3:0] radar_led_status;
    wire [1:0] radar_led_uart;

    // Board B: Stimulus Emulator Top Level (Project #3783)
    reg  [9:0] emu_sw;             // SW[9] = active-high reset
    reg  [1:0] emu_key;
    wire       emu_to_pc_serial;
    wire [9:0] emu_ledr;
    wire [7:0] emu_hex0, emu_hex1, emu_hex2, emu_hex3, emu_hex4, emu_hex5;

    // =========================================================================
    // DUT 1: Radar Top Level (Project #3666)
    // NOTE: Adjust port names below if they differ in your radar_top_level.v
    // =========================================================================
    radar_top_level u_radar_dut (
        .clk             (clk),
        .key_rst_n       (radar_key0_rst_n),
        .key_user        (radar_key1),
        .iRx_serial      (pc_to_radar_serial),
        .o_Tx_Serial     (radar_to_pc_serial),
        .scan_pwm        (scan_pwm_wire),
        .track_pwm       (track_pwm_wire),
        .scan_echo       (1'b0),
        .track_echo      (1'b0),
        .scan_trig       (),
        .track_trig      (),
        .led             (radar_led),
        .led_ctrl_status (radar_led_status),
        .led_uart        (radar_led_uart)
    );

    // =========================================================================
    // DUT 2: Emulator Top Level (Project #3783)
    // =========================================================================
    emulator_top #(
        .LED_HOLD(100) // Shortened for fast simulation
    ) u_emu_dut (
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
        .iRx_serial    (1'b1),
        .o_Tx_Serial   (emu_to_pc_serial),
        .scan_pwm      (scan_pwm_wire) // Direct link: Radar -> Emulator
    );

    // =========================================================================
    // Host PC UART Models (Using the Advisor's Soft IP)
    // =========================================================================
    // 1. Host PC TX -> Radar RX
    reg        host_tx_dv   = 1'b0;
    reg  [7:0] host_tx_byte = 8'd0;
    wire       host_tx_busy;
    wire       host_tx_done;

    uart_tx #(.CLKS_PER_BIT_param(CLKS_PER_BIT)) u_host_tx (
        .i_Clock     (clk),
        .i_Tx_DV     (host_tx_dv),
        .i_Tx_Byte   (host_tx_byte),
        .o_Tx_Active (host_tx_busy),
        .o_Tx_Serial (pc_to_radar_serial),
        .o_Tx_Done   (host_tx_done)
    );

    // 2. Emulator TX -> Host PC RX
    wire       host_rx_dv;
    wire [7:0] host_rx_byte;

    uart_rx #(.CLKS_PER_BIT_param(CLKS_PER_BIT)) u_host_rx (
        .i_Clock     (clk),
        .i_Rx_Serial (emu_to_pc_serial),
        .o_Rx_DV     (host_rx_dv),
        .o_Rx_Byte   (host_rx_byte)
    );

    // =========================================================================
    // Self-Checking Scoreboard (Expected Queue vs. Emulator UART Output)
    // =========================================================================
    reg [7:0] exp_q [0:127];
    integer   wr_ptr     = 0;
    integer   rd_ptr     = 0;
    integer   errors     = 0;
    integer   last_angle = -1;

    task expect_scan_angle;
        input integer angle_deg;
        begin
            // status_tx sends [0xFF, angle] ONLY when angle changes
            if (angle_deg != last_angle) begin
                exp_q[wr_ptr]     = EMU_ID_SCAN;
                exp_q[wr_ptr + 1] = angle_deg[7:0];
                wr_ptr            = wr_ptr + 2;
                last_angle        = angle_deg;
            end
        end
    endtask

    always @(posedge clk) begin
        if (host_rx_dv) begin
            if (rd_ptr >= wr_ptr) begin
                $display("[%0t ns] ERROR: Unexpected byte from Emulator: 0x%02h (%0d)",
                         $time, host_rx_byte, host_rx_byte);
                errors = errors + 1;
            end else begin
                if (host_rx_byte !== exp_q[rd_ptr]) begin
                    $display("[%0t ns] ERROR: Mismatch at byte #%0d -> got 0x%02h (%0d), expected 0x%02h (%0d)",
                             $time, rd_ptr, host_rx_byte, host_rx_byte, exp_q[rd_ptr], exp_q[rd_ptr]);
                    errors = errors + 1;
                end else begin
                    if (rd_ptr[0] == 1'b0)
                        $display("[%0t ns] OK   : Received Header ID = 0x%02h", $time, host_rx_byte);
                    else
                        $display("[%0t ns] OK   : Received Scanner Angle = %0d deg", $time, host_rx_byte);
                end
                rd_ptr = rd_ptr + 1;
            end
        end
    end

    // =========================================================================
    // Helper Tasks: Send Byte & 4-Byte Command Frame to Radar
    // =========================================================================
    task send_uart_byte;
        input [7:0] data;
        begin
            @(posedge clk);
            while (host_tx_busy) @(posedge clk);
            host_tx_byte <= data;
            host_tx_dv   <= 1'b1;
            @(posedge clk);
            host_tx_dv   <= 1'b0;
            // Wait until transmission completes
            @(posedge host_tx_done);
            @(posedge clk);
        end
    endtask

    task send_radar_cmd;
        input [7:0] opcode;
        input [7:0] target_id;
        input [7:0] payload;
        begin
            send_uart_byte(SOF_BYTE);
            send_uart_byte(opcode);
            send_uart_byte(target_id);
            send_uart_byte(payload);
        end
    endtask

    // =========================================================================
    // Helper Task: Set Manual Angle & Wait for PWM + UART Round-Trip
    // =========================================================================
    task test_manual_angle;
        input [4:0] idx; // 0..18 (representing 0..180 deg in 10-deg steps)
        integer expected_deg;
        begin
            expected_deg = idx * 10;
            $display("[%0t ns] --- Commanding Scanner Index %0d (%0d deg) ---",
                     $time, idx, expected_deg);

            expect_scan_angle(expected_deg);
            send_radar_cmd(CMD_SET_MAN_ANG, TGT_SERVO_SCAN, {3'd0, idx});

            // Wait 65 ms (> 3 PWM periods of 20 ms each):
            // - Period 1: completes any ongoing PWM cycle and latches new pulse width
            // - Period 2: generates full new pulse -> pwm2angle -> status_tx -> UART
            // - Period 3: repeats same pulse -> verifies status_tx suppresses duplicates
            #65_000_000;
        end
    endtask

    // =========================================================================
    // Main Stimulus Sequence (Checks 1, 2 & 5)
    // =========================================================================
    initial begin
        $display("=================================================================");
        $display(" Starting Dual-FPGA Co-Simulation (UART -> Radar -> PWM -> Emu) ");
        $display("=================================================================");

        // --- Stage 1: Reset & Idle Verification ---
        radar_key0_rst_n = 1'b0;              // Radar in reset
        radar_key1       = 1'b1;
        emu_sw           = 10'b10_0000_0000;  // Emulator in reset (SW[9] = 1)
        emu_key          = 2'b11;

        repeat (20) @(posedge clk);
        emu_sw[9]        = 1'b0;              // Release Emulator reset
        radar_key0_rst_n = 1'b1;              // Release Radar reset

        // Wait for Radar hw_reset debounce (~20 ms).
        // Note: If you override hw_reset debounce parameter in sim, you can shorten this.
        $display("[%0t ns] Waiting for hw_reset debounce (21 ms)...", $time);
        #21_000_000;

        // Verify MODE_IDLE behavior: scan_pwm must stay 0 and no UART bytes sent
        if (scan_pwm_wire !== 1'b0) begin
            $display("[%0t ns] ERROR: scan_pwm is not 0 during MODE_IDLE!", $time);
            errors = errors + 1;
        end
        if (rd_ptr !== 0) begin
            $display("[%0t ns] ERROR: Emulator transmitted unexpected bytes during MODE_IDLE!", $time);
            errors = errors + 1;
        end

        // --- Stage 2: Manual Mode & Angle Sweep Verification ---
        $display("[%0t ns] Switching Radar to MODE_MANUAL_TEST...", $time);
        send_radar_cmd(CMD_SET_MODE, TGT_ALL_SYS, {6'd0, MODE_MANUAL_TEST});
        #1_000_000; // 1 ms settle

        // Test representative angles across the full range (including repeated command)
        test_manual_angle(5'd0);   //   0 deg
        test_manual_angle(5'd9);   //  90 deg (midpoint)
        test_manual_angle(5'd9);   //  90 deg again -> must NOT emit duplicate UART msg
        test_manual_angle(5'd14);  // 140 deg
        test_manual_angle(5'd18);  // 180 deg (max endpoint)
        test_manual_angle(5'd4);   //  40 deg (step backwards)

        // --- Stage 5: Final Scoreboard Check ---
        if (rd_ptr != wr_ptr) begin
            $display("[%0t ns] ERROR: Expected %0d bytes, but received only %0d bytes!",
                     $time, wr_ptr, rd_ptr);
            errors = errors + 1;
        end

        $display("=================================================================");
        $display(" Summary: %0d bytes expected, %0d bytes received, %0d errors",
                 wr_ptr, rd_ptr, errors);
        if (errors == 0)
            $display(" >>> TEST PASSED <<< ");
        else
            $display(" >>> TEST FAILED <<< ");
        $display("=================================================================");
        $stop;
    end

endmodule