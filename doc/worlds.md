\page bitsim_worlds_guide Worlds

A world is the place that a robot moves in, and that its sensors measure. _bitsim_ has worlds in the plane, for planning, and worlds in
Project Chrono, for simulation. What a robot knows about its world is a map, see \ref bitsim_maps_guide.

\anchor bitsim_worlds_components
## The components of the worlds

The directory `worlds` of `src/bitsim` has the namespace `bitsim::worlds`. The figure shows its components, and the main ways in which they use
each other. It is the third level of \ref bitsim_architecture "the architecture of bitsim". What is dashed is optional: it needs Chrono, and the line following world OpenCV too.

\image html components_worlds.svg "The components of worlds" width=78%

| Component | Meant for | In the code |
| --------- | --------- | ----------- |
| World interface | what a simulated sensor can measure | \ref bitsim::worlds::WorldBase "WorldBase", \ref bitsim::worlds::BodyState "BodyState", \ref bitsim::worlds::RayHit "RayHit" |
| Box world | a place in the plane with boxes, a start and a goal, to plan in | \ref bitsim::worlds::BoxWorld "BoxWorld" |
| Chrono world | letting simulated sensors measure a Chrono system | \ref bitsim::worlds::CHRONO_World "CHRONO_World" |
| Ground | the floor of a Chrono system | \ref bitsim::worlds::add_chrono_ground "add_chrono_ground", \ref bitsim::worlds::make_chrono_material "make_chrono_material", \ref bitsim::worlds::ChronoGroundConfig "ChronoGroundConfig" |
| Box world in Chrono | building a box world in a Chrono system | \ref bitsim::worlds::add_chrono_box_world "add_chrono_box_world", \ref bitsim::worlds::ChronoBoxWorldConfig "ChronoBoxWorldConfig" |
| Line following world | a robot on a track, with boxes in its way | \ref bitsim::worlds::CHRONO_LineFollowingWorld "CHRONO_LineFollowingWorld", \ref bitsim::worlds::LineFollowingWorldConfig "LineFollowingWorldConfig" |

## Setting up the physics engine

A world in Chrono is in a Chrono system, which needs its gravity, its collision system and its solver set.

\anchor bitsim_systems_components
### The components of the systems

The directory `systems` of `src/bitsim` has the namespace `bitsim::systems`. The figure shows its components, and the main ways in which they use
each other. It is the third level of \ref bitsim_architecture "the architecture of bitsim". All of it needs Chrono.

\image html components_systems.svg "The components of systems" width=37%

| Component | Meant for | In the code |
| --------- | --------- | ----------- |
| System | setting the gravity and the collision system | \ref bitsim::systems::setup_chrono_system "setup_chrono_system", \ref bitsim::systems::ChronoSystemConfig "ChronoSystemConfig" |
| Solver | choosing the solver, and how exact it is | \ref bitsim::systems::setup_chrono_solver "setup_chrono_solver", \ref bitsim::systems::ChronoSolverConfig "ChronoSolverConfig" |

## Examples

- A box world to plan in: \ref bitsim_example_grid_planning, \ref bitsim_example_rrt
- A box world in Chrono: \ref bitsim_example_chrono_lidar_mapping
- The line following world: \ref bitsim_example_line_following_infrared_sonar
