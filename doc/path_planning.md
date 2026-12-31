\page bitsim_path_planning_guide Path planning

# Path planning

> **TODO**: this page is still to be written. Until then, the examples below explain what _bitsim_ has.

A path planner finds a way from where the robot is to its goal, without hitting the obstacles of a map. This
page will explain the planners of _bitsim_. The maps they use are in \ref bitsim_maps_guide.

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
