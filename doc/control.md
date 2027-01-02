\page bitsim_control_guide Control

> **TODO**: this page is still to be written. Until then, the examples below explain what _bitsim_ has.

A controller computes the commands that bring a robot to the state we want and keep it there. This page will
explain the controllers of _bitsim_.

\anchor bitsim_control_components
## The components

The directory `control` of `src/bitsim` has the namespace `bitsim::control`. The figure shows its components, and the main ways in which they use
each other. It is the third level of \ref bitsim_architecture "the architecture of bitsim". Most controllers stand alone, as each solves a different problem.

\image html components_control.svg "The components of control" width=100%

| Component | Meant for | In the code |
| --------- | --------- | ----------- |
| PID | bringing one value to its target | \ref bitsim::control::PIDController "PIDController" |
| LQR | controlling a linear model at the least cost | \ref bitsim::control::LQRController "LQRController", \ref bitsim::control::DiscreteLinearModel "DiscreteLinearModel" |
| MPC | the same, with limits on the inputs and the states | \ref bitsim::control::LinearMPC "LinearMPC" |
| Line following | driving along a line, and around what stands on it | \ref bitsim::control::InfraredLineFollower "InfraredLineFollower", \ref bitsim::control::LineDetourDriver "LineDetourDriver" |
| Quadrotor flight control | flying a quadrotor from the sticks of a transmitter | \ref bitsim::control::QuadrotorFlightController "QuadrotorFlightController" |
| Fixed wing autopilot | flying an aircraft, from takeoff to landing | \ref bitsim::control::FixedWingAutopilot "FixedWingAutopilot", \ref bitsim::control::FixedWingMission "FixedWingMission" |
| Commands | what a controller tells a robot, or a pilot an aircraft | \ref bitsim::control::cmds::DiffDriveVelocityCmd "DiffDriveVelocityCmd", \ref bitsim::control::cmds::RCCommand "RCCommand" |

## What it will cover

- Feedback: the error, the command and the control period.
- PID controllers.
- The linear quadratic regulator (LQR).
- Model predictive control (MPC), with limits on the inputs and the states.
- Controllers for a quadrotor and for a fixed wing aircraft.
- How to choose a controller and tune it.

## Examples

- LQR and MPC: \ref bitsim_example_cart_pole_lqr_mpc, \ref bitsim_example_fixed_wing_lqr_mpc
- LQR: \ref bitsim_example_quadrotor_lqr
- MPC: \ref bitsim_example_diff_drive_mpc
- Aircraft: \ref bitsim_example_planar_quadrotor, \ref bitsim_example_fixed_wing_flight

All of them are in \ref bitsim_examples_control "Control".
