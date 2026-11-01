# Archive

Earlier stages of the simulation, kept for reference and comparison. Nothing here is
maintained or used by the current code. Paths inside these files refer to their
original locations.

| Folder | What | Superseded by |
|---|---|---|
| `x3_baseline/` | Sep 2026: Gazebo's stock X3 quadcopter flown with Gazebo's MulticopterVelocityControl (`controllers/`, `controlled_flight.sdf`, `motor_test.sdf`) and its result logs. Git tag `x3-flight-baseline-v1`. | everything |
| `velocity_control_v1/` | Oct 2026: first msqto model, still stabilised by Gazebo's velocity controller (`mission.py`), with hover/rise/waypoints/wobble result logs and plots. | `models/build_model.py`, `fly.py` |
| `betaflight_bringup/debug_tools/` | tools used to find the Betaflight scheduler bug: isolation test, gdb scheduler inspection, fake Gazebo feed, RC/MSP diagnostic logger. | `betaflight/scheduler_fix.patch` |

`betaflight_bringup/original_package/` (the package exactly as first validated in Gazebo
on 26 Oct 2026) was deleted on 1 Nov 2026, after the reorganised code passed the same
flights in Gazebo. Recover it from git history:
`git show 4665ccf:simulation/archive/betaflight_bringup/original_package/tools/msqto_flight.py`.
