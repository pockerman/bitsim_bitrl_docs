\page bitsim_architecture The architecture of bitsim

This page describes how bitsim is built: the layers it is made of, the seams that let the same code
run in a simulation and on a robot, the optional parts and what each brings, and the conventions new
code follows. It is for anyone who wants to add a model, a sensor, a controller or an example, or to
understand why the code is laid out as it is. \ref bitsim_examples "The examples" show what bitsim
does; the guides to \ref bitsim_sensors_guide "sensors", \ref bitsim_actuators_guide "actuators" and
\ref bitsim_robots_guide "robots" go into those parts in depth.

## In one paragraph

bitsim is a C++20 library for robotics, one library, `bitsimlib`, and its headers, which sit next
to their sources in `src/bitsim`. Its core needs only Eigen, Boost, spdlog and threads: the models of
how robots move, rotations and paths, estimators, controllers, planners, meshes and finite elements,
and the utilities under them. Three optional dependencies add the rest: Project Chrono (with
Irrlicht to draw it) for physics and the simulated robots, OpenCV for cameras, and Paho MQTT for
talking to boards and to other processes. The same robot application runs in a simulation or on a
board, because it sees its sensors, its motors and time only through interfaces whose
implementation, a model, Chrono or a board over MQTT, is chosen when the robot is put together.
Python bindings, the RL library bitrl, and a ROS 2 bridge are built on top.

## Layers

@dot
digraph layers {
    rankdir=BT;
    node [shape=box, style="rounded,filled", fillcolor="#f2f2f2", fontname="Helvetica", fontsize=11];
    edge [color="#777777"];

    subgraph cluster_deps {
        label="required"; style=dashed; color="#bbbbbb"; fontname="Helvetica"; fontsize=10;
        req [label="Eigen, Boost, spdlog, threads"];
    }
    subgraph cluster_opt {
        label="optional"; style=dashed; color="#bbbbbb"; fontname="Helvetica"; fontsize=10;
        chrono [label="Project Chrono\n(+ Irrlicht)"];
        opencv [label="OpenCV"];
        mqtt [label="Paho MQTT"];
    }

    core [label="core\nbitsim_types, utils (logging, I/O, concurrency),\nmaths (QP solver), geometry"];
    models [label="models and algorithms\ndynamics, kinematics, trajectory, mesh, fem,\nplanning, estimation, control"];
    devices [label="devices\nsensors and actuators with backends,\nboards, network (MQTT messages)"];
    sim [label="simulation\nrigid_bodies/chrono_robots,\nutils/render (Irrlicht)"];
    runtime [label="runtime\nRobotApp, Runner, Clock, robot IO"];
    dist [label="distributed and co-simulation\nTransport, Synchroniser, ghosts,\nCoSimulation, CoSimParticipant"];
    users [label="examples, tests, Python bindings,\nbitrl, bitsim_ros2", fillcolor="#e8f3e8"];

    core -> req;
    models -> core;
    devices -> models; devices -> core;
    devices -> mqtt [style=dashed]; devices -> opencv [style=dashed];
    sim -> devices; sim -> chrono [style=dashed];
    runtime -> devices;
    dist -> core; dist -> mqtt [style=dashed]; dist -> chrono [style=dashed];
    users -> runtime; users -> sim; users -> dist; users -> models;
}
@enddot

A dashed arrow is an optional dependency: the code that needs it is compiled only when bitsim is
configured with it, so a build without Chrono still has every model, estimator, controller and
planner.

## The source tree

| Directory | What it holds |
| --------- | ------------- |
| `bitsim_types.h`, `bitsim_consts.h` | the basic types, `real_t`, `uint_t`, and aliases of Eigen's, `DynVec`, `DynMat`, `RealMat`...; constants |
| `utils` | logging, files (CSV, JSON), timing, unit conversion; `concurrency`, a thread pool, `parallel_for` and `parallel_map`; `io`, readers, writers and printing; `render`, Irrlicht scenes and views |
| `maths`, `geometry` | maths helpers and a sparse QP solver (ADMM) for MPC; points, rotations, poses in the plane and in 3D, paths in the plane, WGS84 coordinates |
| `dynamics`, `kinematics`, `trajectory` | motion models (differential drive, bicycle, cart-pole, planar and 3D quadrotor, fixed wing with trim and linearisation), which share the `motion_model` concept, and their state; joints, Denavit-Hartenberg, planar and spatial arms; time scaling and tracks |
| `estimation` | Kalman, extended Kalman and particle filters, odometry, gyro heading, magnetometer calibration, EKF-SLAM |
| `control` | PID, LQR, linear MPC, line following, the quadrotor flight controller, the fixed-wing autopilot and its missions |
| `mesh`, `fem`, `planning` | quadrilateral meshes with local refinement; finite elements; occupancy and probability grids, adaptive maps on a mesh, A*, Theta*, RRT, potential fields, harmonic potentials |
| `sensors`, `actuators` | sensors (IMU, GPS, magnetometer, lidar, infrared, ultrasonic, downward and pinhole cameras, battery monitor) and actuators (DC and BLDC motors, servos, H-bridge, battery), each with its `backends`; the messages they exchange |
| `boards`, `network` | boards that drive motors, Arduino over USB or WiFi, a radio transmitter link; MQTT publishers and subscribers |
| `rigid_bodies/chrono_robots` | robots in Chrono, built from a JSON description, and their worlds |
| `runtime` | the robot application and what runs it, the same in a simulation and on a board |
| `distributed`, `cosim` | distributed simulation over a transport; co-simulation of coupled subsystems |
| `extern` | third-party headers that come with bitsim: nlohmann/json and an HTTP client |

Next to `src`: `examples` (14 sections), `tests` (a GoogleTest program a feature), `robots` (JSON
descriptions of robots), `python` (the bindings), `doc` (pages of the repository itself, such as the
MQTT message formats).

## Same code in a simulation and on a robot

The central idea of bitsim's design is that the code a robot runs does not know where it runs. Three
seams make that possible.

### Devices and their backends

A sensor or an actuator is a class the application talks to, `IMUSensor`, `GPSSensor`, `DCMotor`,
and so on, and a backend behind it that does the work:

@dot
digraph backends {
    rankdir=LR;
    node [shape=box, style="rounded,filled", fillcolor="#f2f2f2", fontname="Helvetica", fontsize=11];
    edge [color="#777777"];
    app [label="robot application", fillcolor="#e8f3e8"];
    dev [label="sensor or actuator\nIMUSensor, LidarSensor,\nDCMotor, Servo..."];
    sim [label="SIM_... backend\na model, in the simulation only"];
    chrono [label="CHRONO_... backend\nreads the Chrono world"];
    mqtt [label="MQTT_... backend\na real device on a board"];
    app -> dev;
    dev -> sim; dev -> chrono; dev -> mqtt;
}
@enddot

The backend adds the noise, resolution and limits of the device in a simulation, or carries the
messages to and from a board. A `SensorManager` reads each sensor at its own rate, so an application
gets fresh values only when a sensor is due. Swapping the backend, and nothing else, moves a robot
from the simulation to the hardware.

### Time

A robot application reads time and waits only through a `Clock`: `SimulationClock` steps the
simulation when the application waits, `RealTimeClock` sleeps. The application never calls the
physics engine or the system clock itself.

### The robot application

`RobotApp` is what runs on the robot: `setup()` once, then at every tick `on_sensors()` with the
sensors just read, `step()` every control period, and `done()`; `teardown()` at the end. It sees the
robot only through an IO object, such as `DiffDriveIO`, whose `sync()` brings a simulated robot's
state up to date or exchanges commands and measurements with a board. A `Runner` drives the
application with a clock and an IO, and returns what happened in the run. The same application then
runs against a Chrono robot or against `BoardDiffDriveRobot`, a robot on a board.

## Simulation with Chrono

With Chrono, `rigid_bodies/chrono_robots` builds robots and their worlds: a robot is described in
JSON (see `robots/`), its body, wheels, material and sensors, and the sensors' Chrono backends read
the Chrono world, with ray casts for lidar, infrared and ultrasound, and `ContactCounter` counts a
robot's contacts with obstacles. Irrlicht, in
`utils/render`, draws the scene; it is optional too, and a simulation runs the same without it.
Everything else in bitsim is independent of Chrono, so models, estimators and controllers can be
tested and used without it.

## Distributed simulation and co-simulation

Several participants, threads of one process, processes or machines, can share one simulation:

- a `Transport` carries the messages: `InProcessBus` between threads, `MQTT_Transport` between
  processes or machines, and `LossyTransport`, which adds delays and losses to another, for tests;
- a `Synchroniser` keeps time: in lockstep every participant waits for the state of every other at
  each step, so a run is repeatable whatever the delays; in real time nobody waits, so real robots
  can take part;
- in Chrono, `CHRONO_Ghosts` places the bodies of the other participants in this participant's world
  as fixed boxes that its sensors see and its robots bump into.

Co-simulation couples subsystems that each have their own solver: `CoSimulation` steps them in one
process, loosely or strongly coupled, by the Jacobi or Gauss-Seidel scheme; `CoSimParticipant` does
the same with every subsystem in a process of its own, over a transport and a lockstep
synchroniser. \ref bitsim_parallel_guide "The parallel computing guide" covers the thread pool and
the parallel loops under all this.

## Configurations

| CMake option | Adds | Without it |
| ------------ | ---- | ---------- |
| `ENABLE_CHRONO` | Chrono robots and worlds, Chrono sensor backends, ghosts | the core, the simulated (`SIM_`) and MQTT backends, runtime, distribution without ghosts |
| `BITSIM_IRRLICHT` (needs Chrono) | drawing the Chrono scene | simulations run without a window |
| `ENABLE_OPENCV` | cameras | no camera sensor |
| `ENABLE_MQTT` | MQTT backends, boards, `MQTT_Transport` | in-process only |
| `ENABLE_FEM` | finite elements and the harmonic-potential planner | the other planners |
| `BITSIM_PYTHON` | the Python module, with bitsim linked statically into it | |
| `BITSIM_LOG`, `BITSIM_SANITIZE`, `BITSIM_WERROR` | logging; sanitizers; warnings as errors in Debug | |

The options a build was configured with are in `config.h` (`BITSIM_CHRONO`, `BITSIM_MQTT`, ...) and
in the installed CMake package (`bitsim_WITH_CHRONO`, ...), so code and projects built on bitsim, such
as bitrl's examples, can tell what is there.

## Conventions

- **Eigen through aliases.** Code uses bitsim's aliases from `bitsim_types.h`, `DynVec`, `DynMat`,
  `RealMat2d`..., not Eigen's names directly.
- **Interfaces at the seams, values elsewhere.** Devices, backends, clocks, IO and transports are
  virtual interfaces, because they are swapped at run time; models, filters and controllers are
  plain classes and templates, with their settings in `...Config` structs.
- **One feature a header**, `#ifndef BITSIM_<PATH>_H` guards, never `#pragma once`; clang-format 14
  (`format.sh`); every public class in a Doxygen group (`bitsim_sensors`, `bitsim_runtime`...).
- **Logging** through `BITSIM_LOG_INFO` and its siblings, on spdlog, to named loggers: bitsim logs
  to "bitsim", libraries built on it to their own.
- **Examples** are numbered sections that build on each other, each example with a page; new
  features get new examples, old ones are not changed to show them.

## Build, tests and release

- **CMake** builds `bitsimlib`, shared (static for the Python module), and installs it with its
  headers and a package: `find_package(bitsim)` and `target_link_libraries(... bitsim::bitsim)`.
- **Tests** are GoogleTest programs in `tests/`, one a feature; those of optional parts are built
  only with them.
- **Examples** are built only if the options they need are on.
- **CI** builds and tests the core without Chrono, in Release and Debug, and the Python module with
  its examples, and checks the formatting and the example and documentation pages.
- **Releases** follow conventional commits, with release-please; a `refactor!` or `feat!` commit
  makes a major version.

## Adding to bitsim

- **A model, estimator, controller or planner** goes in its directory, a plain class with a
  `...Config` struct, independent of Chrono, with a test and, if it is worth showing, an example in
  the matching section.
- **A sensor or an actuator** is a device class and a backend base, with at least a `SIM_` backend;
  `CHRONO_` and `MQTT_` backends as needed, and the message it exchanges in `sensors/messages`. See
  \ref bitsim_sensors_guide and \ref bitsim_actuators_guide.
- **A robot application** derives from `RobotApp` and is tested in simulation with a `Runner`, a
  `SimulationClock` and a simulated robot before it goes on a board.
- **An example** goes in the section it belongs to, with a page, registered so that it is built
  only with what it needs.

## Rough edges

- Older parts predate the conventions above: some classes still take their settings one by one or
  use the Doxygen style of their time.
- Chrono-dependent and independent code live side by side in some directories (`kinematics`,
  `sensors/backends`), separated by the build rather than by the tree.
- The Python bindings cover the core, not Chrono, the boards or the runtime.
