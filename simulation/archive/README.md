# Archive

Earlier stages of the simulation, kept for reference and comparison. Nothing here is
maintained or used by the current code. Paths inside these files refer to their
original locations.

| Folder | What | Superseded by |
|---|---|---|
| `x3_baseline/` | Sep 2026: Gazebo's stock X3 quadcopter flown with Gazebo's MulticopterVelocityControl (`controllers/`, `controlled_flight.sdf`, `motor_test.sdf`) and its result logs. Git tag `x3-flight-baseline-v1`. | everything |
| `velocity_control_v1/` | Oct 2026: first msqto model, still stabilised by Gazebo's velocity controller (`mission.py`), with hover/rise/waypoints/wobble result logs and plots. | `models/build_model.py`, `fly.py` |
| `betaflight_bringup/original_package/` | 26 Oct 2026: the Betaflight SITL package exactly as validated in Gazebo (`msqto_flight.py`, `msqto_axis_test.py`, `prepare_model.py`, generated world/model, launch scripts, `BRIDGE_NOTES.md`). | `fly.py`, `msqto_sim/`, `tools/ground_test.py`, `models/`, `worlds/`, `scripts/` |
| `betaflight_bringup/debug_tools/` | tools used to find the Betaflight scheduler bug: isolation test, gdb scheduler inspection, fake Gazebo feed, RC/MSP diagnostic logger. | `betaflight/scheduler_fix.patch` |

`betaflight_bringup/original_package/` is the fallback if the reorganised code
misbehaves in Gazebo. Once `fly.py check`, `hover`, `rise` and
`waypoints missions/square.json` pass in Gazebo with the new layout, it can be
deleted (git history keeps it).
