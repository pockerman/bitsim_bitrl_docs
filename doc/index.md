# bitsim


_bitsim_ is a C++20 library to design and develop robots. It provides utilities to model and simulate
\ref bitsim_robots_guide "robots", with their \ref bitsim_sensors_guide "sensors" and
\ref bitsim_actuators_guide "actuators". It has \ref bitsim_filtering_guide "filtering algorithms", such as the
\ref bitsim_example_kalman_filter "Kalman", \ref bitsim_example_extended_kalman_filter "extended Kalman" and
\ref bitsim_example_monte_carlo_localization "particle" filters, and common
\ref bitsim_control_guide "controllers", such as \ref bitsim::control::PIDController "PID",
\ref bitsim_example_quadrotor_lqr "LQR" and \ref bitsim_example_diff_drive_mpc "MPC". It can also simulate the
whole \ref bitsim_software_stack_guide "software stack" of a robot.

The library uses <a href="https://projectchrono.org/">Project Chrono</a> for realistic physics simulations.
The source is on <a href="https://github.com/pockerman/bitsim">GitHub</a>. See also \ref bitrl_main "bitrl", a
reinforcement learning library which builds on _bitsim_ and further expands its control algorithms.



| ![A simulated robot following a line](line_following_infrared_sonar_lap.gif) | ![An extended Kalman filter fusing the robot's sensors](ekf_sensor_fusion_lap.gif) |
|:--:|:--:|
| A differential drive robot in Chrono follows a line with its infrared elements, and drives around the boxes its ultrasonic sensor hears. \ref bitsim_example_line_following_infrared_sonar "Example" | An extended Kalman filter fuses the encoders, the IMU, the infrared elements, the camera and two sonars: odometry (magenta) drifts, the filter (cyan) stays on the true path (yellow). \ref bitsim_example_ekf_sensor_fusion "Example" |
| ![Line following with a camera on a Raspberry Pi](pi_camera_line_following_lap.gif) | ![A simulated quadrotor flown with RC sticks](quadrotor_rc_simulation_flight.gif) |
| Hardware in the loop: the simulated robot follows the line with the frames of a real camera on a Raspberry Pi, streamed over HTTP. \ref bitsim_example_pi_camera_line_following "Example" | A quadrotor flown from the laptop's keyboard with RC stick commands, through an angle mode flight controller. \ref bitsim_example_quadrotor_rc_simulation "Example" |
| ![An arm following a straight line with inverse kinematics](inverse_kinematics_line.gif) | ![A rapidly exploring random tree planning a path](rrt_planning.gif) |
| A three joint arm in Chrono moves its tip along a straight line, with the joint angles from inverse kinematics at every step. \ref bitsim_example_inverse_kinematics "Example" | A rapidly exploring random tree plans across a warehouse; its path is shortened and compared with A* on an occupancy grid. \ref bitsim_example_rrt "Example" |
| ![Theta* planning a path at any angle on an occupancy grid](grid_planning_theta_star.gif) | ![EKF-SLAM mapping posts while dead reckoning drifts](ekf_slam_map.png) |
| Grid planners side by side on one warehouse: breadth-first search, Dijkstra, A* and, here, Theta*, whose path leaves the grid and cuts across at any angle. \ref bitsim_example_grid_planning "Example" | EKF-SLAM maps the posts of a warehouse from range and bearing sightings while working out where the robot is: dead reckoning (red) drifts through the wall, SLAM (blue) stays on the true path (green). \ref bitsim_example_ekf_slam "Example" |
| ![A mesh refined only along the edges of the obstacles](adaptive_mesh_planning_mesh.gif) | ![Theta* planning a path on the adaptive mesh](adaptive_mesh_planning_theta_star.gif) |
| An adaptive mesh of the warehouse: starting from 1 m elements, each obstacle refines only those its edge passes through, down to 12.5 cm, so the open floor stays coarse: 556 elements to a uniform grid's 2,560. \ref bitsim_example_adaptive_mesh_planning "Example" | Theta* on the adaptive mesh: across the open floor it expands whole 50 cm elements, and finds a 10.37 m path with 160 of them, against 726 cells on the fine grid. \ref bitsim_example_adaptive_mesh_planning "Example" |

| ![A fixed wing aircraft taking off and landing under its autopilot](fixed_wing_flight_takeoff_landing.gif) |
|:--:|
| A fixed wing aircraft with a 6-DOF aerodynamic model takes off, flies a circuit of waypoints under an autopilot designed from its linearised dynamics, and lands with a flare and braking. \ref bitsim_example_fixed_wing_flight "Example" |

## What is in it

| Area | What bitsim has |
| ---- | --------------- |
| Geometry and maths | points, lines, frames, rotation matrices and Euler angles, probability distributions, a quadratic programming solver |
| Kinematics | planar and spatial arms with Denavit-Hartenberg parameters, forward and inverse kinematics, the kinematics of a differential drive |
| Trajectories | point to point motion with time scaling, waypoint trajectories |
| Motion planning | on occupancy grids breadth-first search, Dijkstra, A* and any-angle Theta*; rapidly exploring random trees; a world of box obstacles that both kinds of planner share. See \ref bitsim_maps_guide |
| Mapping | occupancy grids built from range scans, each cell the probability that it is occupied; landmark maps built with EKF-SLAM, with landmark ids or by data association on the Mahalanobis distance. See \ref bitsim_maps_guide |
| Dynamics | differential drive and bicycle models, a cart-pole, a quadrotor, a fixed wing aircraft |
| Sensors | ultrasonic, infrared and IMU sensors, a downward camera, a camera stream; simulated, or real over MQTT. See \ref bitsim_sensors_guide |
| Actuators | DC gear motors with encoders, brushless DC motors; simulated, or real on a board. See \ref bitsim_actuators_guide |
| Robots | a differential drive robot in Chrono, built from a robot file, and the vehicle models. See \ref bitsim_robots_guide |
| Estimation | Kalman and extended Kalman filters, wheel odometry, sensor fusion, EKF-SLAM |
| Control | PID controllers, LQR (discrete and continuous Riccati equations), model predictive control with bounds on the inputs and the states, line following, a quadrotor flight controller, a fixed wing autopilot. LQR and MPC examples: \ref bitsim_example_cart_pole_lqr_mpc "a cart-pole", \ref bitsim_example_quadrotor_lqr "a quadrotor", \ref bitsim_example_diff_drive_mpc "a differential drive robot", \ref bitsim_example_fixed_wing_lqr_mpc "a fixed wing aircraft" |
| Simulation | rigid bodies and robots in Project Chrono, drawn with Irrlicht |
| Hardware in the loop | Arduino boards over USB and Wi-Fi, MQTT sensors and motors, a Raspberry Pi camera |
| Robot applications | one application, run by the same runner, drives the robot in the simulation and on a board with real motors and a real camera. See \ref bitsim_example_sim_to_board_line_following |
| Software stack | the robot's software as tasks in processes, with cores, scheduling, topics and clocks: simulated, to find its timing problems, or run for real on threads. See \ref bitsim_software_stack_guide |
| ROS 2 | <a href="https://github.com/pockerman/bitsim_ros2">bitsim_ros2</a> runs a bitsim robot as a ROS 2 simulator: `cmd_vel` in; odometry, TF, sensors and `/clock` out. See \ref bitsim_ros2_guide |
| Parallel computing | a thread pool, parallel loops, seeds per task, a queue between threads; distributed simulation over MQTT, in lockstep or keeping pace with real robots; co-simulation of coupled subsystems. See \ref bitsim_parallel_guide |

## Where to start

- \ref bitsim_install lists the dependencies, and explains how to build and install the library, and how to
  \ref bitsim_install_documentation "build this site".
- \ref bitsim_examples "The examples" go through the library in order, from its basic types to robots on
  real hardware, and each has a page that explains it. The first is \ref bitsim_example_basic_types.
- \ref bitsim_sensors_guide, \ref bitsim_actuators_guide and \ref bitsim_robots_guide describe the parts a
  robot is made of.
- \ref bitsim_maps_guide describes how a robot's world is held: as shapes, as grids, as landmarks, and
  how the grids and the landmarks are built.
- \ref bitsim_parallel_guide runs work on all the cores, and splits a simulation over processes and
  machines.
- \ref bitsim_software_stack_guide simulates the software that runs on a robot, and its timing; its design is
  in \ref bitsim_software_stack_design "a design note".
- \ref bitsim_ros2_guide drives a bitsim robot from ROS 2: teleop, rviz, and navigation stacks.

## bitrl

\ref bitrl_main "bitrl" is a library for reinforcement learning, built on bitsim: environments, from grid
worlds to Gymnasium's and robots in Chrono, and the algorithms that learn in them, from dynamic programming
to proximal policy optimization, with <a href="https://pytorch.org/cppdocs/">libtorch</a> for the deep
methods. Its pages are under _bitrl_ in the menu: \ref bitrl_main "what it is",
\ref bitrl_install "how to install it" and \ref bitrl_examples "its examples".
