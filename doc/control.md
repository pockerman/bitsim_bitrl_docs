\page bitsim_control_guide Control

# Control

> **TODO**: this page is still to be written. Until then, the examples below explain what _bitsim_ has.

A controller computes the commands that bring a robot to the state we want and keep it there. This page will
explain the controllers of _bitsim_.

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
