# Custom micro-drone Betaflight integration candidate

This is a separate Gazebo 10 bridge, not a modification of the old Iris bridge.
It targets Betaflight commit 4fc1520c5a5decddc8ef07ad57c0e766ea8747ba.
It has NOT been compiled or flight-tested on the user's Ubuntu machine yet.

## First run (motor output inhibited)

Close old Gazebo/SITL instances, receiver scripts and the configurator.
Extract this directory to ~/msqto_sitl/msqto-bf-package.

```bash
cd ~/msqto_sitl/msqto-bf-package
/usr/bin/python3 prepare_model.py
cmake -S plugins -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j8
```

Terminal 1: `bash ~/msqto_sitl/msqto-bf-package/start_betaflight.sh`

Terminal 2: `bash ~/msqto_sitl/msqto-bf-package/start_gazebo.sh`

The first run requires no receiver sender and no arming. The bridge sends ideal
sensor state every physics step, including before Betaflight sends a motor packet.
After startup, [MSQTO] fdm and motor_packets should increase. Targets remain zero
because enable_actuation=false. The resting FRD accelerometer Z should approach
-9.81 m/s^2. The body should settle near z=0.029 m for the reviewed geometry.
If the build fails, stop and report the first compiler error.

## Architecture and deliberate limits

- Gazebo's original MulticopterVelocityControl is removed only in generated files.
- All four MulticopterMotorModel plugins are retained, including mass/inertia,
  thrust coefficient, speed limit, rotor directions and motor time constants.
- This bridge writes gz::msgs::Actuators to the model's Actuators component.
  It never writes joint force or velocity commands itself. Gazebo motor models
  own motor filtering, joint actuation, thrust and reaction torque.
- BF zero-based motor order RR,FR,RL,FL maps to rotor_1,rotor_2,rotor_3,rotor_0.
- The original model's spin pattern differs from the earlier Iris example.
  Before enabling actuation, verify the firmware's yaw mixer direction setting.
  Do not blindly copy Iris PID or yaw settings.
- Normalized motor command is provisionally mapped linearly to 0..6000 rad/s.
  This is a simulation assumption, not a measured motor/ESC response curve.
- Motor packets must be exactly four finite floats in [0,1]. 3D/reversible motor
  mode is not supported. Stale input (>0.25 wall seconds), pause or time rewind
  writes zero actuator commands; motor-model spin-down still applies.
- Data is sent after physics updates. Motors are applied before physics updates.
  This is asynchronous SITL, not strict lockstep; missed motor updates are possible.
- Ideal gyro and specific force are derived from the base link's physical state.
  This is not a noisy IMU sensor or estimator-validation experiment. No IMU
  sensor plugin is required for this initial integration candidate.
- FDM is exactly 18 doubles (144 bytes), with pressure as its last field.
- A synthetic geographic origin is used. Horizontal GPS is pre-mirrored to match
  the explicit mirror in the pinned firmware. It is a small-area approximation;
  validate axis signs before position-control or navigation tests.
- Quaternion and gyro conventions follow the pinned SITL_GAZEBO implementation.
  Dynamic roll, pitch and yaw checks are still required before free flight.
- eeprom.bin is copied once to runtime/, leaving the original configuration intact.
  A source commit check does not prove a stale executable was built from that commit;
  confirm the firmware `version` output if the executable has been rebuilt elsewhere.

## Why the previous bridge is not reused unchanged

The uploaded bridge directly controls joints and sends 296-byte FDM packets with
ESC fields. The pinned firmware receives a 144-byte packet, with pressure at byte
136. UDP receive truncation can explain why previous sensor exchange appeared to
work; the mismatch alone does not establish the cause of stationary Iris rotors.
The old custom world embeds its model, so this generator updates the actual world
and also exports a matching standalone model. Circular propeller discs get a
visual stripe to make rotation observable without changing their physics.

## Undo

Stop these two processes and use the original msqto_sim_v1 launch procedure.
No baseline model, old bridge source, firmware executable or original eeprom is
modified by this package. Do not run the old mission.py against this world: its
velocity-command interface no longer controls stabilization here.

## Reviewed primary sources

- https://github.com/betaflight/betaflight/blob/4fc1520c5a5decddc8ef07ad57c0e766ea8747ba/src/platform/SIMULATOR/sitl.c
- https://github.com/betaflight/betaflight/blob/4fc1520c5a5decddc8ef07ad57c0e766ea8747ba/src/platform/SIMULATOR/sitl_gyro.h
- https://github.com/betaflight/betaflight/blob/4fc1520c5a5decddc8ef07ad57c0e766ea8747ba/src/platform/SIMULATOR/target/SITL/target.h
- https://gazebosim.org/api/sim/10/namespacegz_1_1sim_1_1components.html
- https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1Link.html
