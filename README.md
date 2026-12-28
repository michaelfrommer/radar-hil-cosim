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
├── sim/
│   ├── tb_hil_cosim.v       # Self-checking co-simulation testbench
│   └── run_cosim.ps1        # Compile and run script (Icarus or ModelSim/Questa)
├── sim_build/               # Created by the script: file list, compiled output, waveform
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
| **Host UART RX** | PC -> Radar | Testbench | `radar_top_level.iRx_serial` | 4-byte command frames (`115200` 8N1) |
| **Scanner PWM** | Radar -> Emulator | `radar_top_level.servo_pwm_scan` | `emulator_top.scan_pwm` | 50 Hz servo PWM (`1000–2000 us`) |
| **Status UART TX** | Emulator -> PC | `emulator_top.o_Tx_Serial` | Testbench | 2-byte status frames `[0xFF, angle]` |
| **Scanner Trig / Echo** | Radar <-> Testbench | `us_trigger_scan`, `us_echo_scan` | Not connected | The testbench returns a ~30 cm echo |
| **Tracker Trig / Echo** | TBD | `us_echo_track` tied to `0` | Not connected | Reserved for full closed-loop HIL stage |

The testbench shortens the UART bit time and the PWM period to save simulation time. The PWM pulse widths are the real ones.

---

## 4. Running Simulations

From the repository root, in PowerShell:

```powershell
.\sim\run_cosim.ps1          # Icarus Verilog (default)
.\sim\run_cosim.ps1 -Wave    # Same, then opens the waveform in GTKWave
.\sim\run_cosim.ps1 -Simulator modelsim
```

- **Icarus** needs `iverilog` and `vvp` in your `PATH`, and `gtkwave` for `-Wave`.
- **ModelSim/Questa** needs `vlib`, `vlog` and `vsim` in your `PATH`, and a valid license. This option compiles without errors in Questa 2023.3, but the simulation itself has not been run there yet.

The script collects the RTL files of both projects. Modules that exist in both (`UART_top`, `pulse_stretch`) are compiled once, from `radar_3666`.

### What the Testbench Checks
The radar scans from 40 to 60 degrees. The run passes only if:

1. The emulator decodes 40, 50 and 60 degrees, in this order.
2. At every `us_trigger_scan`, the last completed PWM pulse matches the angle in `curr_idx_scan`.
3. At every `meas_done_scan`, `dist_scan` is 28 to 31 cm.
4. A measurement at 60 degrees completes before the 200 ms timeout.

Look for `HIL CO-SIM PASSED!` at the end of the output. **Do not rely on the exit code:** the script also returns 0 when a check fails.

The waveform is saved to `sim_build/hil_cosim.vcd`. Each run overwrites it.

---

## 5. Verification Milestones
- [x] **Stage 1 (Manual Path):** `PC UART TX` -> `Radar uart_if / main_ctrl` -> `servo_pwm_scan` -> `Emulator pwm2angle / status_tx` -> `PC UART RX`.
- [ ] **Stage 2 (Autonomous Scan & Echo):** Connect `scan_trig` / `scan_echo` and verify 37-cell spatial map generation in `World_Model_Builder`.
- [ ] **Stage 3 (Closed-Loop Dual-Servo Tracking):** Connect `track_pwm`, `track_trig`, and `track_echo` with moving target scenarios in `emulator_top`.

---

## 6. Open Tasks
Task and bug numbers refer to `HANDOFF.md` and `docs/decisions/GAP_REGISTER.md` in `radar_3666`.

- [ ] **Set `REVERB_CLKS` back to `2000`** for both sensors in `sim/tb_hil_cosim.v`, after tasks 7 and 8 are done. The current value, `200_000`, hides bugs B4 and B13 in simulation and does not fix them. With `2000`, check 2 above fails today, because the radar triggers before the servo reaches the new angle. After the two tasks it should pass.
- [ ] **Return a non-zero exit code from `sim/run_cosim.ps1` when a check fails.** Today the script returns 0 even if the output says `HIL CO-SIM COMPLETED WITH ... ERROR(S)`.
