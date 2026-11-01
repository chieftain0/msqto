"""MSQTO offboard flight code for the Betaflight SITL + Gazebo simulation.

  bf_link   UDP/TCP links to Betaflight (RC, MSP) and the Gazebo bridge (ground truth)
  control   outer-loop maths: height/position/heading errors -> stick values
  flight    missions: arm, take off, go to waypoints, land, log, safety checks
  estimate  NoisyTruth: ground truth made imperfect (noise, drift, delay) for M2
  tof       the six simulated ToF sensors (Gazebo topics)
  planner   occupancy grid + A* path planning from a world file
"""
