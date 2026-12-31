\page bitsim_filtering_guide Filtering

# Filtering

> **TODO**: this page is still to be written. Until then, the examples below explain what _bitsim_ has.

A robot does not know its state, for example where it is. It estimates it, from sensors that are noisy and
from a model of how it moves. This page will explain the filters of _bitsim_ that do so.

## What it will cover

- What a filter does: predict with the model, correct with the sensors.
- The Kalman filter, for linear models.
- The extended Kalman filter, for models that are not linear.
- The particle filter.
- Fusing several sensors.
- How to choose a filter and its noise.

## Examples

- Kalman filters: \ref bitsim_example_kalman_filter, \ref bitsim_example_extended_kalman_filter
- Sensor fusion: \ref bitsim_example_ekf_sensor_fusion, \ref bitsim_example_gps_odometry_fusion
- Particle filter: \ref bitsim_example_monte_carlo_localization
- Localisation and mapping together: \ref bitsim_example_ekf_slam,
  \ref bitsim_example_ekf_slam_data_association

All of them are in \ref bitsim_examples_estimation "State estimation".
