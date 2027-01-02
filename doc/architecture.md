\page bitsim_architecture The architecture of bitsim

This document gives a high level overview of _bitsim_'s architecture using the <a href="https://c4model.com">C4 model</a>.
It also discusses the different build options, the conventions that new code has to follow, and how to contribute to the library.


The C4 model is a way to document and communicate software architecture using diagrams at different levels of detail. It was created by Simon Brown. Like a map, it lets us start with a big picture and then zoom in on parts of the system [1]. The four C’s are: **Context, Container, Component, and Code**.
The model uses a small set of concepts [2]. Namely:

- **Person:** A user or role that interacts with a software system.
- **Software system:** Software that provides value to its users, such as an online store.
- **Container:** An application or data store within a software system, such as a web application, an API, or a database.
- **Component:** A group of related functionality within a container, usually accessed through a defined interface.
- **Code element:** An implementation detail, such as a class, interface, or function.
- **Relationship:** A connection showing how elements interact or depend on each other.

The general hierarchy is:

```text
Software system
└── Container
    └── Component
        └── Code elements
```

The essence of the C4 model consists of the following diagrams:

- The system context diagram: shows the system as a whole and how it fits into its surroundings
- The containers diagram: shows the main applications and data stores inside it, their responsibilities, and how they communicate
- The components diagram: shows the major groups of functionality inside that container and how they interact
- The code diagram: shows implementation details, such as classes, interfaces, or functions and their relationships

In what follows we won't discuss the last diagram. Instead, you can check out the \ref bitsim "bitsim API".

Overall, _bitsim_ is a C++20 library for robotics. Compiling the library creates one artifact, namely `bitsimlib`.
How to compile and install the library is discussed in \ref bitsim_install. Several examples of how to use the library
can be found in \ref bitsim_examples. Extra documentation about various topics, such as sensors and filtering, can be found in the
Documentation menu at the top of the page, for example \ref bitsim_sensors_guide and \ref bitsim_filtering_guide.

\anchor bitsim_arch_context
## Level 1: System context diagram

The first diagram in the C4 model is the system context diagram. It shows the system as a whole and how it fits into its surroundings.
It shows:

- The software system being documented.
- The people who use it.
- Other software systems it interacts with.
- The main relationships between them.

The following figure shows the relevant diagram for _bitsim_.

@dot
digraph context {
    rankdir=TB;
    nodesep=0.3; ranksep=0.35;
    compound=true;
    node [shape=box, style="rounded,filled", fontname="Helvetica", fontsize=10, margin="0.2,0.1", fillcolor="#999999", fontcolor="white"];
    edge [color="#707070", fontname="Helvetica", fontsize=9, fontcolor="#505050"];

    dev [label="Robotics developer or designer\n[Person]\n\nModels and simulates robots, and\nwrites the software that runs on them", fillcolor="#08427b"];
    bitrl [label="bitrl\n[Software system]\n\nReinforcement learning library,\nbuilt on bitsim"];

    bitsim [label="bitsim\n[Software system]\n\nC++20 library to design, simulate\nand develop robots", fillcolor="#1168bd", fontsize=11];

    subgraph cluster_required {
        label="Required"; style="rounded"; color="#707070"; fontname="Helvetica"; fontsize=11; fontcolor="#505050"; margin=14;
        eigen [label="Eigen\n[Library]\n\nVectors, matrices,\nlinear algebra"];
        boost [label="Boost\n[Library]\n\nXML for URDF files,\nUUIDs, utilities"];
        spdlog [label="spdlog\n[Library]\n\nLogging"];
        json [label="nlohmann/json\n[Library, shipped with bitsim]\n\nRobot and stack files,\nmessages"];
        {rank=same; eigen -> boost [style=invis];}
    }

    subgraph cluster_optional {
        label="Optional"; style="rounded,dashed"; color="#707070"; fontname="Helvetica"; fontsize=11; fontcolor="#505050"; margin=14;
        node [style="rounded,filled,dashed", color="#303030"];
        chrono [label="Project Chrono\n[Physics engine]\n\nSimulates the robots\nENABLE_CHRONO"];
        irrlicht [label="Irrlicht\n[Library]\n\n3D view, needs Chrono\nBITSIM_IRRLICHT"];
        opencv [label="OpenCV\n[Library]\n\nCamera images\nENABLE_OPENCV"];
        paho [label="Paho MQTT\n[Library]\n\nMessages to boards\nENABLE_MQTT"];
        {rank=same; chrono -> irrlicht [style=invis];}
    }

    dev -> bitsim [label="  builds robot software with"];
    bitrl -> bitsim [label="  takes robots, file I/O and\l  transports from"];
    bitsim -> eigen [lhead=cluster_required, label="always uses  ", minlen=2];
    bitsim -> chrono [lhead=cluster_optional, style=dashed, label="  uses, if built with them", minlen=2];

    // The layout inside the two groups
    eigen -> spdlog [style=invis];
    boost -> json [style=invis];
    chrono -> opencv [style=invis];
    irrlicht -> paho [style=invis];
    {rank=same; dev; bitrl;}
}
@enddot

The following table shows the build flags that tune how _bitsim_ can be compiled.


| Dependency | Needed | For |
| ---------- | ------ | --- |
| Eigen | always | vectors, matrices and linear algebra |
| Boost | always | reading and writing the XML of URDF files, UUIDs and small utilities |
| spdlog | always | logging |
| nlohmann/json | always; shipped with bitsim | robot files, stack files and messages |
| Project Chrono | optional, `ENABLE_CHRONO` | the physics of the simulated robots and their worlds |
| Irrlicht | optional, `BITSIM_IRRLICHT`; needs Chrono | a window to watch a simulation in |
| OpenCV | optional, `ENABLE_OPENCV` | camera images |
| Paho MQTT | optional, `ENABLE_MQTT` | messages to and from boards, and between simulations. See \ref bitsim_mqtt "the MQTT messages" |

\anchor bitsim_arch_containers
## Level 2: Containers diagram

Level 2 is the containers diagram. It zooms into the software system.
It shows the main applications and data stores inside it, their responsibilities, and how they communicate.
_bitsim_ is a software library that user applications link against. As a C++ library, its components communicate by including functionality from other files.
At runtime, objects communicate via messages in a traditional OOP approach.

Thus, the containers diagram for our case shows the directories under `src/bitsim` and the purpose of each. An arrow goes from a directory to one that it uses, that is, whose headers it includes.

\image html bitsim_directories.svg "The directories of bitsimlib, and which uses which" width=100%

A red arrow joins two directories that use each other. The directories are grouped by purpose, and their position in the figure means nothing else.

Two things are not in the figure, as most directories use them: the headers directly in `src/bitsim`, with the basic types and the
constants, and `extern`, with the third party headers that come with _bitsim_.

| Directory | Meant for | Uses |
| --------- | --------- | ---- |
| `distributed` | splitting a simulation over several processes or computers | `network`, `utils` |
| `runtime` | running robot applications, and simulating the software stack of a robot | `actuators`, `boards`, `control`, `distributed`, `estimation`, `geometry`, `maths`, `network`, `rigid_bodies`, `sensors`, `utils` |
| `cosim` | coupling subsystems that are simulated separately | `distributed`, `maths`, `utils` |
| `rigid_bodies` | describing the bodies of robots, and simulating them | `actuators`, `estimation`, `geometry`, `network`, `runtime`, `sensors`, `utils`, `worlds` |
| `worlds` | the environments that robots move in | `control`, `geometry`, `planning`, `rigid_bodies`, `sensors`, `systems`, `trajectory` |
| `systems` | setting up the physics engine | - |
| `actuators` | the devices that move a robot, simulated or real | `boards`, `network` |
| `sensors` | the devices that measure the robot and its surroundings, simulated or real | `actuators`, `geometry`, `network`, `utils`, `worlds` |
| `boards` | the boards that the devices of a robot are connected to | `control`, `network` |
| `control` | implementation of control algorithms | `dynamics`, `maths`, `sensors` |
| `planning` | implementation of planning algorithms | `fem`, `geometry`, `mesh`, `worlds` |
| `estimation` | implementation of state estimation algorithms | `dynamics`, `maths`, `trajectory`, `utils` |
| `trajectory` | describing motions in time | - |
| `dynamics` | mathematical models of how robots move | `maths` |
| `kinematics` | the geometry of mechanisms, such as arms | `geometry`, `maths` |
| `utils` | general tools that are not about robots | `control`, `dynamics`, `geometry` |
| `geometry` | shapes, positions and orientations | `utils` |
| `mesh` | dividing space into cells | `geometry` |
| `fem` | solving equations on meshes, with finite elements | `mesh` |
| `maths` | general mathematics that the algorithms need | - |
| `network` | sending and receiving messages over a network | `utils` |

### How the directories are coupled

Two directories that use each other cannot be changed or reused separately. There are five such pairs:

| Directories | Because |
| ----------- | ------- |
| `geometry` and `utils` | `origin.cpp` uses `require.h`, and `render/quadrotor_view.cpp` the rotations |
| `planning` and `worlds` | `potential_field.h` uses `BoxWorld`, which uses the occupancy grids |
| `rigid_bodies` and `runtime` | the differential drive robot implements an interface of the runtime, and a plant of the runtime simulates that robot |
| `rigid_bodies` and `worlds` | the differential drive robot uses `chrono_world.h`, and the line following world uses that robot |
| `sensors` and `worlds` | the simulated sensors measure the world, and the line following world uses the downward camera |

\anchor bitsim_arch_components
## Level 3: Components diagram

The component diagram zooms into one container. It shows the major groups of functionality inside that container and how they interact.
For our case, this means that we zoom into each one of the directories listed in the previous diagram. In order to avoid creating over-complicated diagrams, we provide a link for every
main directory in _bitsim_, which points to the documentation of its components:

- \ref bitsim_actuators_components "Actuators"
- \ref bitsim_boards_components "Boards"
- \ref bitsim_cosim_components "Co-simulation"
- \ref bitsim_control_components "Control"
- \ref bitsim_distributed_components "Distributed simulation"
- \ref bitsim_dynamics_components "Dynamics"
- \ref bitsim_filtering_components "Estimation"
- \ref bitsim_fem_components "Finite elements"
- \ref bitsim_kinematics_components "Kinematics"
- \ref bitsim_planning_components "Planning"
- \ref bitsim_rigid_bodies_components "Rigid bodies"
- \ref bitsim_software_stack_components "Runtime"
- \ref bitsim_sensors_components "Sensors"
- \ref bitsim_systems_components "Systems"
- \ref bitsim_trajectory_components "Trajectory"
- \ref bitsim_worlds_components "Worlds"

A build without Chrono still has every motion model, estimator, controller and planner, and the simulated (`SIM_`) and MQTT
backends. What is missing is the robots and the worlds in Chrono, the setup of its systems, the kinematics of the arms, which uses
Chrono's frames, and the ghosts of a distributed simulation.


## Simulation with Chrono

With Chrono, `rigid_bodies/chrono_robots` builds robots and their worlds: a robot is described in
JSON (see `robots/`), its body, wheels, material and sensors. Its simulated sensors measure a world, `WorldBase`, and `CHRONO_World`
is a Chrono system as such a world: it casts the rays of the lidar and the ultrasonic sensors, and gives the infrared elements the
reflectance of the floor. `ContactCounter` counts a robot's contacts with obstacles. Irrlicht, in `utils/render`, draws the scene; it is optional too,
and a simulation runs the same without it. Motion models,
estimators, controllers and planners are independent of Chrono, so they can be tested and used without it.


## Configurations

| CMake option | Adds | Without it |
| ------------ | ---- | ---------- |
| `ENABLE_CHRONO` | Chrono robots and worlds, the kinematics of arms, ghosts | the core, the simulated (`SIM_`) and MQTT backends, runtime, distribution without ghosts |
| `BITSIM_IRRLICHT` (needs Chrono) | drawing the Chrono scene | simulations run without a window |
| `ENABLE_OPENCV` | cameras | no camera sensor |
| `ENABLE_MQTT` | MQTT backends, the Arduino motor board, `MQTT_Transport` | messages between threads, or between processes of one computer over Unix sockets |
| `ENABLE_FEM` | finite elements and the harmonic-potential planner | the other planners |
| `BITSIM_PYTHON` | the Python module, with bitsim linked statically into it | |
| `BITSIM_LOG`, `BITSIM_SANITIZE`, `BITSIM_WERROR` | logging; sanitizers; warnings as errors in Debug | |

The options a build was configured with are in `bitsim_config.h` (`BITSIM_CHRONO`, `BITSIM_MQTT`, ...) and
in the installed CMake package (`bitsim_WITH_CHRONO`, ...), so code and projects built on bitsim, such
as bitrl's examples, can tell what is there.

## Conventions

- Eigen through aliases. Code uses bitsim's aliases from `bitsim_types.h`, `DynVec`, `DynMat`,
  `RealMat2d`..., not Eigen's names directly.
- Interfaces at the seams, values elsewhere. Devices, backends, clocks, IO and transports are
  virtual interfaces, because they are swapped at run time; models, filters and controllers are
  plain classes and templates, with their settings in `...Config` structs.
- One feature a header, `#ifndef BITSIM_<PATH>_H` guards, never `#pragma once`; clang-format 14
  (`format.sh`); every public class in a Doxygen group (`bitsim_sensors`, `bitsim_runtime`...).
- Logging through `BITSIM_LOG_INFO` and its siblings, on spdlog, to named loggers: bitsim logs
  to "bitsim", libraries built on it to their own.
- Examples are numbered sections that build on each other, each example with a page; new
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

## References

1. [Introduction | C4 model](https://c4model.com/introduction)
2. [Abstractions | C4 model](https://c4model.com/abstractions)


