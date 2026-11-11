"""MSQTO offboard flight code for the Betaflight SITL + Gazebo simulation.

  bf_link   UDP/TCP links to Betaflight (RC, MSP) and the Gazebo bridge (ground truth)
  control   outer loop: position -> velocity -> attitude cascade, height, heading -> sticks
  guidance  smooth waypoint following (Euclidean switching, pure pursuit)
  flight    missions: arm, take off, go to waypoints, land, log, safety checks
  estimate  NoisyTruth: ground truth made imperfect (noise, drift, delay) for M2
  tof_estimate  position and velocity from the ToF sensors + IMU attitude only (M3)
  tof       the six simulated ToF sensors (Gazebo topics)
  tof_model ray-traced ToF readings from a pose on a known map
  planner   occupancy grid + A* path planning from a world file
"""
