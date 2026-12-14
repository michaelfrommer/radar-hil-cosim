# Dual-FPGA Hardware-in-the-Loop (HIL) Co-Simulation
**Project #3666 (Autonomous Dual-Servo Radar) <-> Project #3783 (Ultrasonic Radar Stimulus Emulator)**  
**Target Hardware:** 2x Terasic DE10-Lite (Intel MAX 10 `10M50DAF484C7G`, 50 MHz)

---

## 1. Repository Structure

This integration repository links both team repositories as **Git Submodules**, keeping each team's codebase clean while sharing a unified verification environment:

```text
radar-hil-cosim/
├── external/
│   ├── radar_3666/          # Submodule: Project #3666 (Radar & Tracking System)
│   └── emulator_3783/       # Submodule: Project #3783 (Stimulus Hardware Emulator)
├── tb/
│   └── tb_dual_fpga_manual_loop.v   # End-to-end co-simulation testbench
├── sim/                     # Simulation scripts (.do for ModelSim/Questa, .vvp outputs)
├── .gitattributes           # Enforces LF line endings across Windows/Linux/macOS
└── README.md
```

---

## 2. Getting Started (Git Workflow)

### First-Time Clone
Always clone with `--recurse-submodules` so both external RTL repositories are populated automatically:
```bash
git clone --recurse-submodules <REPO_URL>
cd radar-hil-cosim
```

*(If you already cloned without the flag, run: `git submodule update --init --recursive`)*

### Pulling Latest RTL Updates from Either Team
When either group pushes new RTL changes to their respective repository, update the submodules here:
```bash
git submodule update --remote --merge
```
Once verified, commit the updated submodule pointers in this integration repo:
```bash
git add external/
git commit -m "Update RTL submodules to latest verified commits"
```

---

## 3. Inter-Board Signal Mapping (Current Scope)

| Signal | Direction | Source (`radar_3666`) | Destination (`emulator_3783`) | Notes |
| :--- | :---: | :--- | :--- | :--- |
| **Host UART RX** | PC -> Radar | TB `u_host_tx` | `radar_top_level.iRx_serial` | 4-byte command frames (`115200` 8N1) |
| **Scanner PWM** | Radar -> Emulator | `radar_top_level.scan_pwm` | `emulator_top.scan_pwm` | 50 Hz servo PWM (`1000–2000 us`) |
| **Status UART TX** | Emulator -> PC | `emulator_top.o_Tx_Serial` | TB `u_host_rx` | 2-byte status frames `[0xFF, angle]` |
| **Tracker / Echo / Trig** | TBD | Tied off (`0`) | Tied off (`0`) | Reserved for full closed-loop HIL stage |

---

## 4. Running Simulations

### Option A: Quick Simulation in VS Code (Icarus Verilog)
Ensure `iverilog` and `vvp` are installed and in your system `PATH`.

1. Compile (note that shared Soft IP like `UART_top.v` is compiled **once** from `radar_3666` to avoid duplicate module definitions):
```bash
iverilog -g2001 -o sim/cosim.vvp \
    -I external/radar_3666/rtl/common \
    tb/tb_dual_fpga_manual_loop.v \
    external/radar_3666/rtl/radar_top_level.v \
    external/radar_3666/rtl/common/*.v \
    external/radar_3666/rtl/uart_ip/*.v \
    external/radar_3666/rtl/uart_if/*.v \
    external/radar_3666/rtl/main_ctrl/*.v \
    external/radar_3666/rtl/servo_ctrl/*.v \
    external/radar_3666/rtl/ui_led/*.v \
    external/emulator_3783/rtl/emulator_top.v \
    external/emulator_3783/rtl/pwm2angle.v \
    external/emulator_3783/rtl/status_tx.v \
    external/emulator_3783/rtl/leds_ctrl.v
```

2. Run:
```bash
vvp sim/cosim.vvp
```

---

### Option B: Intel Quartus Prime / ModelSim / Questa (Recommended for Full System)
Because both projects instantiate the advisor's `UART_top` Soft IP (and potentially `pulse_stretch`), compiling everything into a single `work` library in ModelSim/Questa will cause module overwrites. Use **separate libraries (`radar_lib` and `emu_lib`)** via a `.do` script (`sim/run_quartus_cosim.do`):

```tcl
# Create isolated libraries for each FPGA design
vlib work
vlib radar_lib
vlib emu_lib

# 1. Compile Project #3666 (Radar) into radar_lib
vlog -work radar_lib +incdir+../external/radar_3666/rtl/common \
    ../external/radar_3666/rtl/common/*.v \
    ../external/radar_3666/rtl/uart_ip/*.v \
    ../external/radar_3666/rtl/uart_if/*.v \
    ../external/radar_3666/rtl/main_ctrl/*.v \
    ../external/radar_3666/rtl/servo_ctrl/*.v \
    ../external/radar_3666/rtl/ui_led/*.v \
    ../external/radar_3666/rtl/radar_top_level.v

# 2. Compile Project #3783 (Emulator) into emu_lib
vlog -work emu_lib \
    ../external/emulator_3783/rtl/uart/*.v \
    ../external/emulator_3783/rtl/*.v

# 3. Compile Top-Level Co-Sim Testbench into work
vlog -work work ../tb/tb_dual_fpga_manual_loop.v

# 4. Launch simulation resolving sub-modules from their respective libraries
vsim -voptargs=+acc -L radar_lib -L emu_lib work.tb_dual_fpga_manual_loop
add wave -r /*
run -all
```

To run from ModelSim / Questa Intel FPGA Edition:
1. Open ModelSim/Questa (or launch via **Quartus Prime -> Tools -> Run Simulation Tool -> RTL Simulation**).
2. `cd` into the `sim/` directory and execute:
```tcl
do run_quartus_cosim.do
```

---

## 5. Verification Milestones
- [x] **Stage 1 (Manual Path):** `PC UART TX` -> `Radar uart_if / main_ctrl` -> `scan_pwm` -> `Emulator pwm2angle / status_tx` -> `PC UART RX`.
- [ ] **Stage 2 (Autonomous Scan & Echo):** Connect `scan_trig` / `scan_echo` and verify 37-cell spatial map generation in `World_Model_Builder`.
- [ ] **Stage 3 (Closed-Loop Dual-Servo Tracking):** Connect `track_pwm`, `track_trig`, and `track_echo` with moving target scenarios in `emulator_top`.