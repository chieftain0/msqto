# MSQTO: Betaflight SITL + Gazebo simulation

Runs Betaflight (software-in-the-loop) as the stabilisation controller for the custom
`msqto_1003` micro-drone in Gazebo 10 (Jetty), with a Python outer-loop flight controller.

Status (26 Oct 2026): hover, altitude-change and waypoint missions fly in Gazebo on the
custom model, position error under 1.5 cm. **Ideal simulation**: perfect sensors, position
from the simulator, provisional mass/inertia/thrust. Validates the software stack, not hardware.

## Layout

| Path | What it is |
|---|---|
| `plugins/` | `MsqtoBetaflightBridge` Gazebo plugin (v3) + CMake |
| `prepare_model.py` | Generates the Betaflight world/model from `msqto_sim_v1` |
| `generated/` | Generated world + model used by `start_gazebo.sh` |
| `start_betaflight.sh`, `start_gazebo.sh` | Launchers (Betaflight first, then Gazebo) |
| `runtime/eeprom.bin` | Betaflight configuration used for all tests |
| `firmware/msqto_scheduler_fix.patch` | Required Betaflight patch (see below) |
| `tools/` | Flight controller, ground tests, diagnostics, stand-in physics sim |

## Data flow

| Port | Direction | Content |
|---|---|---|
| UDP 9003 | Gazebo → Betaflight | 144-byte sensor packet, 1 kHz, wall-clock timestamps |
| UDP 9002 | Betaflight → Gazebo | 4 motor commands (0–1) |
| UDP 9004 | script → Betaflight | RC channels (AETR + AUX1 arm, AUX2 angle) |
| UDP 9005 | Gazebo → script | Ground-truth state, 200 Hz |
| TCP 5761 | script/Configurator ↔ Betaflight | MSP / CLI |

## Setup

1. Betaflight source at commit `4fc1520c5a5decddc8ef07ad57c0e766ea8747ba` (config repo `e1d87e7`) in
   `~/msqto_sitl/betaflight`, then apply the patch and build:
   ```bash
   cd ~/msqto_sitl/betaflight
   git apply /path/to/firmware/msqto_scheduler_fix.patch
   make CONFIG=SITL_GAZEBO -j8
   ```
2. Build the bridge: `cmake -S plugins -B build && cmake --build build -j8`
3. Run: `bash start_betaflight.sh`, then `bash start_gazebo.sh`, then
   `/usr/bin/python3 tools/msqto_flight.py check` (then `hover`, `rise`, `waypoints`).

## Fixes found during integration

- **Betaflight scheduler bug** (`scheduler.c`): after one gyro-loop overrun, recovery always
  scheduled the next deadline in the future; on fast hosts the gyro/PID/RX tasks never ran
  again (gyro rate 0, BOOTGRACE never cleared). Patch drops the `1 +` so the overdue deadline runs.
- **Yaw gyro sign** (bridge v3): yaw rate sent as +FLU z; the old sign gave the yaw loop
  positive feedback.
- **Stick mapping**: config uses ACTUAL rates (rc_rate 7, srate 67, expo 0, angle_limit 60);
  ANGLE-mode target is nonlinear in stick, inverted exactly in `msqto_flight.py`.
- Hover throttle ≈ 1660 (≈66 %).

## Next

GPS-denied flight: simulated ToF sensors (×6) and optical flow, an EKF state estimator,
wall-relative navigation in a corridor/obstacle world.
