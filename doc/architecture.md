\page bitsim_architecture The architecture of bitsim

This document gives a high level overview of _bitsim_ architecture using the <a href="https://c4model.com">C4 model</a>.
It also discusses the different build options, the conventions that new code has to follow, and how to contibute to bitsim.

Overall, _bitsim_ is a C++20 library for robotics. Compiling the library creates one artifact: `bitsimlib`.
The  core of _bitsim_ needs only Eigen, Boost, spdlog and threads.

This page describes how bitsim is built, with the <a href="https://c4model.com">C4 model</a>: four
diagrams that zoom in step by step, from bitsim among the people and systems around it, to what
gets built and run, to the parts of the library, to the few interfaces that hold it together. Two
more diagrams show one run of a robot application and where things run, in a simulation and on a
real robot. The page ends with the build options, the conventions new code follows, and how to add
to bitsim. It is for anyone who wants to add a model, a sensor, a controller or an example, or to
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

## Reading the diagrams

| Level | Diagram | The question it answers |
| ----- | ------- | ----------------------- |
| 1 | \ref bitsim_arch_context "System context" | Who uses bitsim, and which systems does it work with? |
| 2 | \ref bitsim_arch_containers "Containers" | What is built and run, and how do those parts talk? |
| 3 | \ref bitsim_arch_components "Components" | What is `bitsimlib` made of, and what depends on what? |
| 4 | \ref bitsim_arch_code "Code" | Which interfaces let the same code run in a simulation and on a robot? |
| | \ref bitsim_arch_dynamic "Dynamic" | What happens, in order, when a robot application runs? |
| | \ref bitsim_arch_deployment "Deployment" | Where does each part run, in a simulation and on a real robot? |

The colours are the same in every diagram:

| Colour | Means |
| ------ | ----- |
| dark blue | a person, or bitsim itself at level 1 |
| blue | a container of bitsim: something it builds or ships |
| light blue | a component inside `bitsimlib`, or a class at level 4 |
| grey | outside bitsim: other systems, libraries, hardware |

Each box says its name, its kind in brackets, and in a line or two what it does. An arrow reads
"uses", and its label says for what or how. A dashed arrow or box is optional: the code behind it
is compiled only when bitsim is configured with it.

\anchor bitsim_arch_context
## Level 1: System context

The first diagram in the C4 model is the systme context diagram.
bitsim sits between the people who write robot software and the systems that software runs on: a
physics engine in a simulation, boards and sensors on a real robot.

@dot
digraph context {
    rankdir=TB;
    nodesep=0.5; ranksep=0.7;
    node [shape=box, style="rounded,filled", fontname="Helvetica", fontsize=10, margin="0.2,0.1"];
    edge [color="#707070", fontname="Helvetica", fontsize=9, fontcolor="#505050"];

    dev [label="Robotics developer or student\n[Person]\n\nWrites robot applications, models,\ncontrollers; runs the examples", fillcolor="#08427b", fontcolor="white"];
    py [label="Python user\n[Person]\n\nScripts and notebooks with\nthe core of bitsim", fillcolor="#08427b", fontcolor="white"];
    rlr [label="RL researcher\n[Person]\n\nTrains agents on\nsimulated robots", fillcolor="#08427b", fontcolor="white"];

    bitsim [label="bitsim\n[Software system]\n\nModels, estimators, controllers, planners;\nsimulated and real robots behind one interface;\ndistributed and co-simulation", fillcolor="#1168bd", fontcolor="white", fontsize=11];

    bitrl [label="bitrl\n[Software system]\n\nReinforcement learning library", fillcolor="#999999", fontcolor="white"];
    ros [label="bitsim_ros2 and ROS 2\n[Software system]\n\nBridge node; teleop, rviz,\nSLAM Toolbox, Nav2", fillcolor="#999999", fontcolor="white"];
    chrono [label="Project Chrono + Irrlicht\n[Software system]\n\nMultibody physics,\ncollisions, 3D view", fillcolor="#999999", fontcolor="white", style="rounded,filled,dashed"];
    broker [label="MQTT broker\n[Software system]\n\nSuch as Mosquitto; carries\ndevice and state messages", fillcolor="#999999", fontcolor="white", style="rounded,filled,dashed"];
    robot [label="Robot hardware\n[External system]\n\nArduino or Raspberry Pi boards,\nmotors, sensors, cameras", fillcolor="#999999", fontcolor="white", style="rounded,filled,dashed"];

    dev -> bitsim [label="builds on, in C++"];
    py -> bitsim [label="imports the module"];
    rlr -> bitrl [label="trains with"];
    bitrl -> bitsim [label="types, logging, transports,\nrobot dynamics"];
    ros -> bitsim [label="runs a robot application"];
    bitsim -> chrono [label="steps the world,\nreads sensors", style=dashed];
    bitsim -> broker [label="publishes commands,\nsubscribes to readings", style=dashed];
    robot -> broker [label="readings and state\n(JSON over MQTT)", style=dashed];
    bitsim -> robot [label="camera stream (HTTP),\nArduino over USB", style=dashed];

    {rank=same; dev; py; rlr;}
    {rank=same; bitrl; ros;}
    {rank=same; chrono; broker; robot;}
}
@enddot

| System | Relationship to bitsim |
| ------ | ---------------------- |
| <a href="https://github.com/pockerman/bitrl">bitrl</a> | depends on bitsim: its basic types, logging, file I/O, threads and transports, and the robots it trains. bitsim knows nothing of bitrl |
| <a href="https://github.com/pockerman/bitsim_ros2">bitsim_ros2</a> | a ROS 2 package that runs a bitsim robot as a ROS 2 simulator, `cmd_vel` in, odometry, TF, sensors and `/clock` out. bitsim itself never depends on ROS. See \ref bitsim_ros2_guide |
| Project Chrono, Irrlicht | optional: the physics of the simulated robots and their worlds, and a window to watch them in |
| MQTT broker | optional: every message between bitsim and a board, and between participants of a distributed simulation, goes through it. See \ref bitsim_mqtt "the MQTT messages" |
| Robot hardware | optional: boards that drive motors and read sensors, and cameras that stream over HTTP |

\anchor bitsim_arch_containers
## Level 2: Containers

Level 2 in the C4 model is the containers diagram.
In C4 a container is something that is built and run, or deployed, on its own. bitsim is a library,
so most of its containers are the library and the programs built on it.
@dot
digraph containers {
    rankdir=TB;
    nodesep=0.4; ranksep=0.6;
    compound=true;
    node [shape=box, style="rounded,filled", fontname="Helvetica", fontsize=10, margin="0.2,0.1"];
    edge [color="#707070", fontname="Helvetica", fontsize=9, fontcolor="#505050"];

    dev [label="Developer\n[Person]", fillcolor="#08427b", fontcolor="white"];
    py [label="Python user\n[Person]", fillcolor="#08427b", fontcolor="white"];

    subgraph cluster_bitsim {
        label="bitsim [Software system]"; style="dashed"; color="#1168bd"; fontname="Helvetica"; fontsize=11; fontcolor="#1168bd";

        lib [label="bitsimlib\n[C++20 shared library]\n\nEvery model, device, backend,\nruntime and transport", fillcolor="#438dd5", fontcolor="white"];
        pkg [label="Headers and CMake package\n[Installed files]\n\nfind_package(bitsim),\nbitsim::bitsim, config.h", fillcolor="#438dd5", fontcolor="white"];
        apps [label="Examples\n[C++ executables]\n\n14 numbered sections,\none program an example", fillcolor="#438dd5", fontcolor="white"];
        tests [label="Tests\n[GoogleTest executables]\n\nOne program a feature", fillcolor="#438dd5", fontcolor="white"];
        pymod [label="Python module bitsim\n[pybind11 extension + package]\n\n_bitsim, with bitsimlib\nlinked statically", fillcolor="#438dd5", fontcolor="white", style="rounded,filled,dashed"];
        robots [label="Robot descriptions\n[JSON files + meshes]\n\nBody, wheels, sensors\nand their backends", fillcolor="#438dd5", fontcolor="white"];
        fw [label="Board sketch\n[Arduino program]\n\nDrives motors, reads\nencoders, speaks MQTT", fillcolor="#438dd5", fontcolor="white", style="rounded,filled,dashed"];
    }

    bitrl [label="bitrl\n[Software system]", fillcolor="#999999", fontcolor="white"];
    ros [label="bitsim_ros2\n[ROS 2 package]", fillcolor="#999999", fontcolor="white"];
    chrono [label="Chrono + Irrlicht\n[C++ libraries]", fillcolor="#999999", fontcolor="white", style="rounded,filled,dashed"];
    opencv [label="OpenCV\n[C++ library]", fillcolor="#999999", fontcolor="white", style="rounded,filled,dashed"];
    broker [label="MQTT broker\n[Server]", fillcolor="#999999", fontcolor="white", style="rounded,filled,dashed"];
    cam [label="Camera server\n[HTTP, MJPEG]\n\nSuch as a Raspberry Pi", fillcolor="#999999", fontcolor="white", style="rounded,filled,dashed"];

    dev -> apps [label="runs"];
    dev -> pkg [label="builds against"];
    py -> pymod [label="import bitsim"];
    apps -> lib [label="links"];
    tests -> lib [label="links"];
    apps -> robots [label="reads"];
    pkg -> lib [label="describes"];
    bitrl -> pkg [label="find_package"];
    ros -> pkg [label="find_package"];
    lib -> chrono [label="links", style=dashed];
    lib -> opencv [label="links", style=dashed];
    lib -> broker [label="Paho MQTT, JSON", style=dashed];
    lib -> cam [label="HTTP", style=dashed];
    fw -> broker [label="WiFi, JSON", style=dashed];
}
@enddot

| Container | Technology | Where | What it is for |
| --------- | ---------- | ----- | -------------- |
| `bitsimlib` | C++20 shared library | `src/bitsim` | all of bitsim's code; every other container uses it |
| Headers and CMake package | installed headers, `bitsimConfig.cmake`, `config.h` | the install prefix | lets other projects build on bitsim and tell which options it has (`bitsim_WITH_CHRONO`...) |
| Examples | C++ executables | `examples`, 14 sections | show each feature, from rotations to distributed simulation; each has a page |
| Tests | GoogleTest executables | `tests` | one program a feature; those of optional parts only with them |
| Python module | pybind11 extension `_bitsim`, package `bitsim` | `python` | the core of bitsim in Python: dynamics, estimation, control, planning, geometry, meshes, FEM, sensors and actuators |
| Robot descriptions | JSON, OBJ meshes | `robots` | what a robot is made of, and which backend each device uses; the same file for a simulated and a real robot |
| Board sketch | Arduino (`.ino`) | `examples/09_hardware_in_the_loop` | the program on a real robot's motor board, which follows the MQTT convention |

\anchor bitsim_arch_components
## Level 3: Components of bitsimlib

The components are at leve 3 of the C4 model. What is a component?
Inside `bitsimlib` the components are its directories, in layers: each uses only those below it. (Do we have a strictly layered architecture? If yes what are the layesr?)

@dot
digraph components {
    rankdir=BT;
    nodesep=0.35; ranksep=0.55;
    node [shape=box, style="rounded,filled", fillcolor="#85bbf0", fontname="Helvetica", fontsize=10, margin="0.15,0.08"];
    edge [color="#707070", fontname="Helvetica", fontsize=9, fontcolor="#505050"];

    subgraph cluster_deps {
        label="required"; style=dashed; color="#bbbbbb"; fontname="Helvetica"; fontsize=10;
        req [label="Eigen, Boost, spdlog, threads", fillcolor="#999999", fontcolor="white"];
    }
    subgraph cluster_opt {
        label="optional"; style=dashed; color="#bbbbbb"; fontname="Helvetica"; fontsize=10;
        chrono [label="Project Chrono\n(+ Irrlicht)", fillcolor="#999999", fontcolor="white"];
        opencv [label="OpenCV", fillcolor="#999999", fontcolor="white"];
        mqtt [label="Paho MQTT", fillcolor="#999999", fontcolor="white"];
    }

    subgraph cluster_lib {
        label="bitsimlib [Container]"; style="dashed"; color="#438dd5"; fontname="Helvetica"; fontsize=11; fontcolor="#438dd5";

        core [label="Core\n[Component]\n\nbitsim_types, utils (logging, I/O,\nconcurrency), maths (QP solver), geometry"];
        models [label="Models and algorithms\n[Component]\n\ndynamics, kinematics, trajectory, mesh, fem,\nplanning, estimation, control"];
        devices [label="Devices\n[Component]\n\nsensors and actuators with backends,\nboards, network (MQTT messages)"];
        sim [label="Simulation\n[Component]\n\nrigid_bodies/chrono_robots,\nutils/render (Irrlicht)"];
        runtime [label="Runtime\n[Component]\n\nRobotApp, Runner, Clock, robot IO"];
        dist [label="Distributed and co-simulation\n[Component]\n\nTransport, Synchroniser, ghosts,\nCoSimulation, CoSimParticipant"];
    }

    users [label="Examples, tests, Python module,\nbitrl, bitsim_ros2", fillcolor="#438dd5", fontcolor="white"];

    core -> req;
    models -> core;
    devices -> models; devices -> core;
    devices -> mqtt [style=dashed]; devices -> opencv [style=dashed];
    sim -> devices; sim -> runtime; sim -> chrono [style=dashed];
    runtime -> devices;
    dist -> core; dist -> mqtt [style=dashed]; dist -> chrono [style=dashed];
    users -> runtime; users -> sim; users -> dist; users -> models;
}
@enddot

A build without Chrono still has every model, estimator, controller and planner, and the
simulated (`SIM_`) and MQTT backends; only the Chrono robots, the Chrono backends and the ghosts are
missing.

| Component | Directories | What it holds |
| --------- | ----------- | ------------- |
| Core | `bitsim_types.h`, `bitsim_consts.h` | the basic types, `real_t`, `uint_t`, and aliases of Eigen's, `DynVec`, `DynMat`, `RealMat`...; constants |
| | `utils` | logging, files (CSV, JSON), timing, unit conversion; `concurrency`, a thread pool, `parallel_for` and `parallel_map`; `io`, readers, writers and printing; `render`, Irrlicht scenes and views |
| | `maths`, `geometry` | maths helpers, distributions, and a sparse QP solver (ADMM) for MPC; points, rotations, poses in the plane and in 3D, paths in the plane, WGS84 coordinates |
| Models and algorithms | `dynamics`, `kinematics`, `trajectory` | motion models (differential drive, bicycle, cart-pole, planar and 3D quadrotor, fixed wing with trim and linearisation), which share the `motion_model` concept, and their state; joints, Denavit-Hartenberg, planar and spatial arms; time scaling and tracks |
| | `estimation` | Kalman, extended Kalman and particle filters, odometry, gyro heading, magnetometer calibration, EKF-SLAM |
| | `control` | PID, LQR, linear MPC, line following, the quadrotor flight controller, the fixed-wing autopilot and its missions |
| | `mesh`, `fem`, `planning` | quadrilateral meshes with local refinement; finite elements; occupancy and probability grids, adaptive maps on a mesh, A*, Theta*, RRT, potential fields, harmonic potentials |
| Devices | `sensors`, `actuators` | sensors (IMU, GPS, magnetometer, lidar, infrared, ultrasonic, downward and pinhole cameras, battery monitor) and actuators (DC and BLDC motors, servos, H-bridge, battery), each with its `backends`; the messages they exchange |
| | `boards`, `network` | boards that drive motors, Arduino over USB or WiFi, a radio transmitter link; MQTT publishers and subscribers |
| Simulation | `rigid_bodies/chrono_robots` | robots in Chrono, built from a JSON description, and their worlds |
| Runtime | `runtime` | the robot application and what runs it, the same in a simulation and on a board |
| Distributed and co-simulation | `distributed`, `cosim` | distributed simulation over a transport; co-simulation of coupled subsystems |
| (third party) | `extern` | headers that come with bitsim: nlohmann/json and an HTTP client |

### Devices and their backends

The Devices component is where the simulation and the hardware part ways. A sensor or an actuator
is a class the application talks to, `IMUSensor`, `LidarSensor`, `DCMotor`, and so on, and a
backend behind it that does the work:

@dot
digraph backends {
    rankdir=LR;
    nodesep=0.3;
    node [shape=box, style="rounded,filled", fillcolor="#85bbf0", fontname="Helvetica", fontsize=10, margin="0.15,0.08"];
    edge [color="#707070", fontname="Helvetica", fontsize=9, fontcolor="#505050"];

    app [label="Robot application\n[Runtime]", fillcolor="#438dd5", fontcolor="white"];
    mgr [label="SensorManager\n[Component]\n\nreads each sensor\nat its own rate"];
    dev [label="Sensor or actuator\n[Component]\n\nIMUSensor, LidarSensor,\nDCMotor, Servo..."];
    sim [label="SIM_... backend\n\na model with noise,\nresolution, limits"];
    chr [label="CHRONO_... backend\n\nreads the Chrono world,\nray casts"];
    mq [label="MQTT_... backend\n\na real device\non a board"];
    http [label="MJPEG_HTTP backend\n\na camera stream"];
    chrono [label="Chrono world", fillcolor="#999999", fontcolor="white"];
    broker [label="MQTT broker", fillcolor="#999999", fontcolor="white"];
    cam [label="Camera server", fillcolor="#999999", fontcolor="white"];

    app -> mgr [label="due readings"];
    app -> dev [label="commands"];
    mgr -> dev [label="read"];
    dev -> sim; dev -> chr; dev -> mq; dev -> http;
    chr -> chrono [style=dashed];
    mq -> broker [label="<robot>/<device>/...", style=dashed];
    http -> cam [style=dashed];
}
@enddot

The backend adds the noise, resolution and limits of the device in a simulation, or carries the
messages to and from a board. The robot file names each device's backend, so swapping the backend,
and nothing else, moves a robot from the simulation to the hardware.

\anchor bitsim_arch_code
## Level 4: Code

C4 leaves the code level to whoever needs it. In bitsim it is worth drawing only at the seams: the
few virtual interfaces that are swapped at run time. Everything else, the models, filters and
controllers, are plain classes and templates, with their settings in `...Config` structs.

### The runtime

@dot
digraph runtime_code {
    rankdir=TB;
    nodesep=0.35; ranksep=0.5;
    node [shape=record, style=filled, fillcolor="#dbe9f9", color="#438dd5", fontname="Helvetica", fontsize=9];
    edge [color="#707070", fontname="Helvetica", fontsize=8, fontcolor="#505050"];

    runner [label="{Runner\<IO\>|+ Runner(Clock&, IO&)\l+ run(RobotApp\<IO\>&, Options) : RunStats\l+ tick_period(app, options)\l}"];
    app [label="{«interface»\nRobotApp\<IO\>|+ control_period() : real_t\l+ setup(IO&)\l+ on_sensors(read, t)\l+ step(t, IO&)\l+ done() : bool\l+ teardown(IO&)\l}"];
    clock [label="{«interface»\nClock|+ now() : real_t\l+ wait_until(t)\l}"];
    simclock [label="{SimulationClock|steps the simulation\lwhen the application waits\l}"];
    rtclock [label="{RealTimeClock|sleeps\l}"];
    io [label="{«interface»\nRobotIO|+ sensors() : SensorManager&\l+ sync(t)\l+ is_ready() : bool\l+ stop()\l}"];
    ddio [label="{«interface»\nDiffDriveIO|+ set_velocity(v, omega)\l+ odometry() : Pose\l}"];
    chr [label="{CHRONO_DiffDriveRobot|a robot in the Chrono world\l}"];
    board [label="{BoardDiffDriveRobot|a robot on a board, over MQTT\l}"];
    user [label="{YourApp : DiffDriveApp|the robot application\l}", fillcolor="#438dd5", fontcolor="white"];
    mgr [label="{SensorManager|+ get\<T\>(name)\l}"];

    runner -> app [label="drives"];
    runner -> clock [label="waits on"];
    runner -> io [label="syncs"];
    simclock -> clock [arrowhead=empty];
    rtclock -> clock [arrowhead=empty];
    ddio -> io [arrowhead=empty];
    chr -> ddio [arrowhead=empty];
    board -> ddio [arrowhead=empty];
    user -> app [arrowhead=empty];
    io -> mgr [label="owns", arrowhead=diamond];
}
@enddot

A hollow arrowhead is "derives from". `DiffDriveApp` is `RobotApp<DiffDriveIO>`. The application
never calls the physics engine or the system clock: it reads time and waits only through a `Clock`,
and sees the robot only through its IO.

### Devices, transports and co-simulation

@dot
digraph devices_code {
    rankdir=TB;
    nodesep=0.3; ranksep=0.5;
    node [shape=record, style=filled, fillcolor="#dbe9f9", color="#438dd5", fontname="Helvetica", fontsize=9];
    edge [color="#707070", fontname="Helvetica", fontsize=8, fontcolor="#505050"];

    sensor [label="{«interface»\nSensorBase|+ init()\l+ read_values() : vector\<real_t\>\l+ sensor_units()\l+ backend_ptr()\l}"];
    backend [label="{«interface»\nSensorBackendBase|+ read_values() : vector\<real_t\>\l+ add_visual_shape(...)\l}"];
    imu [label="{IMUSensor, LidarSensor, GPSSensor...}"];
    kinds [label="{SIM_..., CHRONO_..., MQTT_...,\nMJPEG_HTTP backends}"];
    transport [label="{«interface»\nTransport|+ publish(bytes)\l+ receive(timeout) : optional\<string\>\l}"];
    tkinds [label="{InProcessBus::Endpoint \| MQTT_Transport \| LossyTransport}"];
    sync [label="{Synchroniser|lockstep or real time\l}"];
    sub [label="{«interface»\nCoSimSubsystem|+ outputs(inputs)\l+ do_step(t, H, u_begin, u_end)\l+ save() / restore()\l}"];

    imu -> sensor [arrowhead=empty];
    sensor -> backend [label="has one"];
    kinds -> backend [arrowhead=empty];
    tkinds -> transport [arrowhead=empty];
    sync -> transport [label="uses"];
    cosim [label="{CoSimulation \| CoSimParticipant|step the subsystems, Jacobi\lor Gauss-Seidel\l}"];
    odesub [label="{OdeSubsystem|an ODE with its own solver\l}"];
    cosim -> sub [label="steps"];
    cosim -> transport [label="participant: over", style=dashed];
    odesub -> sub [arrowhead=empty];
}
@enddot

Actuators follow the same pattern as sensors, with a backend base per kind of actuator,
`DCMotorBackendBase` and `ServoBackendBase`. The radio transmitter link, `RCTransmitterBase`, has
a simulated backend, `SIM_RCLink`, that flies a simulated quadrotor.

\anchor bitsim_arch_dynamic
## Dynamic view: one run of a robot application

`RobotApp` is what runs on the robot: `setup()` once, then at every tick `on_sensors()` with the
sensors just read, `step()` every control period, and `done()`; `teardown()` at the end. A `Runner`
drives it with a clock and an IO, and returns what happened in the run:

@dot
digraph dynamic {
    rankdir=LR;
    nodesep=0.3;
    node [shape=box, style="rounded,filled", fillcolor="#85bbf0", fontname="Helvetica", fontsize=10];
    edge [color="#707070", fontname="Helvetica", fontsize=9, fontcolor="#505050"];

    start [label="Runner::run", shape=oval, fillcolor="#438dd5", fontcolor="white"];
    setup [label="1. app.setup(io)"];
    wait [label="2. clock.wait_until(next tick)\n(simulation: steps the world)"];
    sync [label="3. io.sync(t)\n(Chrono state, or\nMQTT messages)"];
    read [label="4. sensors due?\napp.on_sensors(read, t)"];
    step [label="5. control period due?\napp.step(t, io)"];
    done [label="6. app.done() or\nduration over?"];
    end [label="7. app.teardown(io)\n→ RunStats", shape=oval, fillcolor="#438dd5", fontcolor="white"];

    start -> setup -> wait -> sync -> read -> step -> done;
    done -> wait [label="no", constraint=false];
    done -> end [label="yes"];
}
@enddot

The tick is the shortest of the control period and the sensors' sampling periods, unless the
options give one. With a `SimulationClock`, waiting is what advances the simulation, so the same
loop runs faster or slower than real time without a change to the application.

\anchor bitsim_arch_deployment
## Deployment: in a simulation and on a robot

The same application binary, or the same source built for the board's computer, runs in two
places. Only the robot file's backends and the clock differ.

@dot
digraph deployment {
    rankdir=LR;
    nodesep=0.4; ranksep=0.6;
    compound=true;
    node [shape=box, style="rounded,filled", fontname="Helvetica", fontsize=10];
    edge [color="#707070", fontname="Helvetica", fontsize=9, fontcolor="#505050"];

    subgraph cluster_sim {
        label="Simulation: a laptop or workstation"; style="rounded"; color="#999999"; fontname="Helvetica"; fontsize=10;
        app1 [label="Robot application\n+ bitsimlib\n\nSimulationClock", fillcolor="#438dd5", fontcolor="white"];
        chr1 [label="CHRONO_DiffDriveRobot\n+ Chrono world\n(+ Irrlicht window)", fillcolor="#85bbf0"];
        app1 -> chr1 [label="DiffDriveIO"];
    }

    subgraph cluster_real {
        label="Real robot"; style="rounded"; color="#999999"; fontname="Helvetica"; fontsize=10;
        subgraph cluster_pi {
            label="Raspberry Pi (or a laptop)"; style="rounded,dashed"; color="#bbbbbb"; fontsize=9;
            app2 [label="Robot application\n+ bitsimlib\n\nRealTimeClock", fillcolor="#438dd5", fontcolor="white"];
            board [label="BoardDiffDriveRobot", fillcolor="#85bbf0"];
            camsrv [label="Camera server\n(MJPEG over HTTP)", fillcolor="#999999", fontcolor="white"];
            app2 -> board [label="DiffDriveIO"];
        }
        broker [label="MQTT broker", fillcolor="#999999", fontcolor="white"];
        mcu [label="Arduino board\n(board sketch)\nmotors, encoders, sensors", fillcolor="#999999", fontcolor="white"];
        board -> broker [label="<robot>/motors/command"];
        mcu -> broker [label="<robot>/<device>/data,\n/state, /status"];
        board -> camsrv [label="HTTP"];
    }
}
@enddot

A distributed simulation adds more participants to the left picture, threads of one process,
processes, or machines, linked by a transport, and a real robot can be one of them.

## Simulation with Chrono

With Chrono, `rigid_bodies/chrono_robots` builds robots and their worlds: a robot is described in
JSON (see `robots/`), its body, wheels, material and sensors, and the sensors' Chrono backends read
the Chrono world, with ray casts for lidar, infrared and ultrasound, and `ContactCounter` counts a
robot's contacts with obstacles. Irrlicht, in `utils/render`, draws the scene; it is optional too,
and a simulation runs the same without it. Everything else in bitsim is independent of Chrono, so
models, estimators and controllers can be tested and used without it.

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

Each kind of addition lands in one component, and the diagrams above say which:

- **A model, estimator, controller or planner** goes in its directory of Models and algorithms, a
  plain class with a `...Config` struct, independent of Chrono, with a test and, if it is worth
  showing, an example in the matching section.
- **A sensor or an actuator** goes in Devices: a device class and a backend base, with at least a
  `SIM_` backend; `CHRONO_` and `MQTT_` backends as needed, and the message it exchanges in
  `sensors/messages`. See \ref bitsim_sensors_guide and \ref bitsim_actuators_guide.
- **A robot application** derives from `RobotApp` and is tested in simulation with a `Runner`, a
  `SimulationClock` and a simulated robot before it goes on a board.
- **A new kind of robot** implements an IO interface, such as `DiffDriveIO`, once for Chrono and once
  for a board, so that applications written against it run on both.
- **An example** goes in the section it belongs to, with a page, registered so that it is built
  only with what it needs.

## Rough edges

- Older parts predate the conventions above: some classes still take their settings one by one or
  use the Doxygen style of their time.
- Chrono-dependent and independent code live side by side in some directories (`kinematics`,
  `sensors/backends`), separated by the build rather than by the tree.
- The Python bindings cover the core, not Chrono, the boards or the runtime.
- Only the differential drive robot has an IO interface, and so a robot application; the quadrotor
  and the fixed wing are driven by their own loops in the examples.
