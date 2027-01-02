\page bitsim_filtering_guide Filtering

> **TODO**: this page is still to be written. Until then, the examples below explain what _bitsim_ has.

A robot does not know its state, for example where it is. It estimates it, from sensors that are noisy and
from a model of how it moves. This page will explain the filters of _bitsim_ that do so.

\anchor bitsim_filtering_components
## The components

The filters are in the directory `estimation` of `src/bitsim`, and the namespace `bitsim::estimation`. The figure shows its components, and how
they use each other. It is the third level of \ref bitsim_architecture "the architecture of bitsim". A dashed arrow is a choice: the filter
takes any motion model that has what it needs.

\image html components_estimation.svg "The components of estimation" width=100%

| Component | Meant for | Classes |
| --------- | --------- | ------- |
| Kalman filter | estimating the state of a linear model | \ref bitsim::estimation::KalmanFilter "KalmanFilter" |
| Extended Kalman filter | estimating the state of a model that is not linear | \ref bitsim::estimation::ExtendedKalmanFilter "ExtendedKalmanFilter" |
| Particle filter | estimating a state whose distribution can have any shape | \ref bitsim::estimation::ParticleFilter "ParticleFilter" |
| Bases of models | writing a model for a Kalman filter | \ref bitsim::estimation::KFModelBase "KFModelBase", \ref bitsim::estimation::KFMotionModelBase "KFMotionModelBase" |
| Sensor fusion | locating a differential drive robot from all its sensors | \ref bitsim::estimation::DiffDriveEKF "DiffDriveEKF" |
| Localisation and mapping | locating a robot in a place it does not know, and mapping its landmarks | \ref bitsim::estimation::EKFSlam "EKFSlam" |
| Dead reckoning | following a robot from how its wheels and its gyroscope turn | \ref bitsim::estimation::DiffDriveOdometry "DiffDriveOdometry", \ref bitsim::estimation::GyroHeading "GyroHeading" |
| Calibration | taking the distortions off the readings of a magnetometer | \ref bitsim::estimation::MagnetometerCalibration "MagnetometerCalibration" |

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
