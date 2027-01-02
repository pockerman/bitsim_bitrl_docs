\page bitsim_path_planning_guide Path planning

> **TODO**: this page is still to be written. Until then, the examples below explain what _bitsim_ has.

A path planner finds a way from where the robot is to its goal, without hitting the obstacles of a map. This
page will explain the planners of _bitsim_. The maps they use are in \ref bitsim_maps_guide.

\anchor bitsim_planning_components
## The components

The directory `planning` of `src/bitsim` has the namespace `bitsim::planning`. The figure shows its components, and the main ways in which they use
each other. It is the third level of \ref bitsim_architecture "the architecture of bitsim". A planner needs to know where the free space is, and each kind of planner asks a different map. What is dashed is optional: it needs the finite elements.

\image html components_planning.svg "The components of planning" width=100%

| Component | Meant for | In the code |
| --------- | --------- | ----------- |
| Occupancy grid | a map of square cells that are free or occupied | \ref bitsim::planning::OccupancyGrid "OccupancyGrid" |
| Probability grid | building a map from the ranges that a robot measured | \ref bitsim::planning::ProbabilityGrid "ProbabilityGrid" |
| Adaptive map | a map that is fine only near the obstacles | \ref bitsim::planning::AdaptiveOccupancyMap "AdaptiveOccupancyMap" |
| Graph search | searching any graph for the best path | \ref bitsim::planning::a_star "a_star", \ref bitsim::planning::bfs "bfs", \ref bitsim::planning::theta_star "theta_star" |
| Grid search | searching an occupancy grid | \ref bitsim::planning::a_star_grid "a_star_grid", \ref bitsim::planning::bfs_grid "bfs_grid", \ref bitsim::planning::theta_star_grid "theta_star_grid" |
| Mesh search | searching an adaptive map | \ref bitsim::planning::a_star_mesh "a_star_mesh", \ref bitsim::planning::bfs_mesh "bfs_mesh", \ref bitsim::planning::theta_star_mesh "theta_star_mesh" |
| Random trees | planning by sampling the free space, without a map of cells | \ref bitsim::planning::RRT "RRT" |
| Potential field | planning by following forces: the goal pulls, the obstacles push | \ref bitsim::planning::PotentialField "PotentialField" |
| Harmonic potential | the same, with a field that has no local minima | \ref bitsim::planning::HarmonicPotential "HarmonicPotential" |

## What it will cover

- What a planner needs: a map, a start, a goal and the size of the robot.
- Search on a grid: breadth-first search, Dijkstra, A* and Theta*.
- Search on an adaptive mesh.
- Rapidly exploring random trees.
- Potential fields and harmonic potentials.
- How to choose a planner.
- From a path to a motion of the robot.

## Examples

- Grids: \ref bitsim_example_grid_planning
- Adaptive mesh: \ref bitsim_example_adaptive_mesh_planning
- Random trees: \ref bitsim_example_rrt
- Potentials: \ref bitsim_example_potential_field, \ref bitsim_example_harmonic_potential

All of them are in \ref bitsim_examples_planning "Mapping and motion planning".
