\page bitsim_kinematics_guide Kinematics and trajectories

Kinematics says where the parts of an arm are when its joints turn, and how to turn the joints to reach a point. A trajectory says when
to be where along a path. How a vehicle moves is in \ref bitsim_robots_guide.

\anchor bitsim_kinematics_components
## The components of the kinematics

The directory `kinematics` of `src/bitsim` has the namespace `bitsim::kinematics`. The figure shows its components, and the main ways in which they use
each other. It is the third level of \ref bitsim_architecture "the architecture of bitsim". All of it needs Chrono, whose frames it uses.

\image html components_kinematics.svg "The components of kinematics" width=43%

| Component | Meant for | In the code |
| --------- | --------- | ----------- |
| Planar arm | an arm of two links that moves in a plane | \ref bitsim::kinematics::PlanarArm "PlanarArm" |
| Spatial arm | an arm of three joints that moves in space | \ref bitsim::kinematics::SpatialArm "SpatialArm", \ref bitsim::kinematics::spatial_fk "spatial_fk", \ref bitsim::kinematics::spatial_ik "spatial_ik" |
| Denavit-Hartenberg | describing any chain of revolute joints with a table | \ref bitsim::kinematics::DHRow "DHRow", \ref bitsim::kinematics::dh_fk "dh_fk" |
| Joint | the frame of a joint that has turned | \ref bitsim::kinematics::joint_rotation "joint_rotation" |

\anchor bitsim_trajectory_components
## The components of the trajectories

The directory `trajectory` of `src/bitsim` has the namespace `bitsim::trajectory`. The figure shows its components, and the main ways in which they use
each other. It is the third level of \ref bitsim_architecture "the architecture of bitsim". It uses no other directory of _bitsim_.

\image html components_trajectory.svg "The components of trajectory" width=58%

| Component | Meant for | In the code |
| --------- | --------- | ----------- |
| Point to point | a straight motion from one point to another | \ref bitsim::trajectory::PointToPoint "PointToPoint" |
| Time scaling | how fast to go along a path | \ref bitsim::trajectory::TimeScaling "TimeScaling" |
| Laws of motion | how smoothly to start and to stop | \ref bitsim::trajectory::CubicTimeScaling "CubicTimeScaling", \ref bitsim::trajectory::QuinticTimeScaling "QuinticTimeScaling", \ref bitsim::trajectory::TrapezoidalTimeScaling "TrapezoidalTimeScaling" |
| Track | a closed line for a robot to follow | \ref bitsim::trajectory::RoundedRectangle "RoundedRectangle" |

## Examples

- Arms: \ref bitsim_example_forward_kinematics, \ref bitsim_example_inverse_kinematics
- Trajectories: \ref bitsim_example_point_to_point
