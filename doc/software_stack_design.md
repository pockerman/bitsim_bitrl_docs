\page bitsim_software_stack_design Design note: simulating a robot's software stack

**Status: proposal, revised after the first review. Once it is agreed and the code exists, its
user-facing parts move to a guide and to \ref bitsim_architecture.**

For the concepts, what a software stack is, why its timing matters and how to reason about it, see
\ref bitsim_software_stack_guide "the guide to simulating a robot's software stack". This note is the
design behind it, and the record of its effect on \ref bitsim_architecture "the architecture", for
when that page is updated.

## The goal

A robot is not one loop. It is a set of programs on one or more computers: drivers that read
sensors at their own rates, an estimator that fuses them, a planner that is slow and runs now and
then, a controller that must run on time, perhaps a mission layer above them all. They run as
threads in processes, on cores they share, exchange messages that take time to arrive, and each
process reads its own clock. Whether the robot behaves well depends on all of that, not only on the
algorithms: a controller that is late because the planner held the core, an estimator that fuses an
IMU sample with a GPS fix it believes is 30 ms younger than it is, a queue that drops lidar scans.

bitsim should let a user describe such a stack, run it against a simulated robot, and see both the
robot's behaviour and the timing of the software: when each task ran, how long data took from a
sensor to the motors, which deadlines were missed. It must be

- **deterministic**: the same description and seed give the same run, so a change can be compared
  with what it changed;
- **efficient**: the software costs little to simulate next to the physics, so a run goes as fast
  as Chrono can step the robot, and many configurations
  can be compared in one sitting;
- **easy**: a stack described in a file next to the robot file, tasks written as small classes,
  and the same tasks able to run on a real board later.

## What bitsim has today, and what it lacks

\ref bitsim_architecture "The runtime" already separates the robot's code from where it runs. Its
pieces:

- **The robot IO** is the boundary between the robot's software and the robot, its hardware
  abstraction layer, in the role of a ROS 2 `hardware_interface`. `RobotIO` holds what every robot
  has: its sensors, `sync(t)`, the moment software and robot exchange data, `is_ready()` and `stop()`.
  An interface per kind of robot adds how it is commanded and what it knows of itself:
  `DiffDriveIO` adds `set_velocity(v, ω)`, which the robot turns into wheel speeds, and `odometry()`,
  the pose integrated from the wheel encoders, never the true pose, which a real robot does not know.
  Behind it, `CHRONO_DiffDriveRobot` simulates the robot and `BoardDiffDriveRobot` talks to the real
  one; the software cannot tell which.
- **The `RobotApp`** is the robot's software. It is templated on the IO, `RobotApp<IO>`, so other kinds
  of robot can follow the differential drive.
- **The `Runner`** runs the app: `setup()` once; then at every tick it asks the robot's
  `SensorManager` which sensors are due, which reads them, and passes those just read to
  `on_sensors()`, where the app **processes** the readings, an estimator update or a line found in an
  image; every control period it calls `step()`, where the app **decides and commands** the
  actuators through the IO; `teardown()` at the end. Sensing and control are split because they run
  at different rates.
- **The `Clock`** gives the time and does the waiting: in a simulation, waiting steps the simulation.

Only two examples use the runtime, `sim_to_board_line_following` and `chrono_lidar_mapping`; the
others write their own loop.

The runtime models an ideal computer:

| On a real robot | In the `Runner` today |
| --------------- | --------------------- |
| tasks in several threads and processes | one loop, one thread |
| computing takes time; tasks delay and preempt each other | `on_sensors()` and `step()` take no time |
| messages between tasks have latency, queues and losses | the application reads the sensors directly, at once |
| each process has its own clock, offset and drifting | one perfect clock |
| late tasks, old data, dropped messages | a count of skipped ticks |

The ideal computer is worth keeping: it is the quickest way to get an algorithm right. What is
missing is the step after it, the same software on a realistic computer.

Two more gaps stand in the way of examples that are quick to run:

- **Every simulated robot needs Chrono.** `DiffDriveIO` has two implementations,
  `CHRONO_DiffDriveRobot` and `BoardDiffDriveRobot`. The kinematic models in `dynamics` have no IO.
- **A simulated sensor is written once per source of truth.** Sensors have three kinds of backend.
  `CHRONO_` backends (IMU, lidar, infrared, ultrasonic) take the truth from Chrono: ray casts against
  its collision shapes, the accelerations of its bodies. `SIM_` backends (GPS, magnetometer, battery
  monitor) are handed the truth by whoever runs the simulation. `MQTT_` and `MJPEG_HTTP` backends
  read real devices. A `CHRONO_` backend is really a simulated sensor whose truth comes from Chrono,
  so a lidar without Chrono would mean a second lidar, with its noise, resolution and limits written
  again.

## The idea: simulate the computer, not only the robot

Add to the runtime a small **discrete-event simulator of the software**: tasks, the cores they run
on, the messages they exchange and the clocks they read, all in simulated time. Nothing runs in
parallel: the simulator keeps a queue of events in time order and handles them one by one. The
task's code itself runs instantly on the host; its **execution time is modelled**, and decides when
the task's outputs appear and what else had to wait. This is the approach of TrueTime (Lund
University) for control loops on real-time kernels and networks, and the vocabulary is the one of
ROS 2: nodes, topics, executors.

The robot's body, the **plant**, is one more participant: the simulator advances it in fixed steps,
and sensor tasks read it when they run. The robot's dynamics come from **Chrono**, the 3D multibody
engine bitsim already uses: bitsim does not model the physics of the body itself. A kinematic robot
without physics exists for tests, which run where Chrono is not built, and for a first example. The
software does not know which it runs on.

The tasks reach the robot **only through topics**: sensor topics come in, a command topic goes out,
`/cmd_vel` for a differential drive robot, `/motor_speeds` or `/thrust_rates` for a quadrotor. The
plant declares which command messages it accepts. So the stack simulator says nothing about the kind
of robot, and a new kind needs only a plant and its command messages.

@dot
digraph idea {
    rankdir=LR;
    nodesep=0.3; ranksep=0.5;
    compound=true;
    node [shape=box, style="rounded,filled", fillcolor="#85bbf0", fontname="Helvetica", fontsize=10];
    edge [color="#707070", fontname="Helvetica", fontsize=9, fontcolor="#505050"];

    subgraph cluster_cpu0 {
        label="core 0"; style="rounded"; color="#999999"; fontname="Helvetica"; fontsize=10;
        subgraph cluster_drivers {
            label="process: drivers"; style="rounded,dashed"; color="#bbbbbb"; fontsize=9;
            imu [label="imu_driver\n200 Hz"]; enc [label="encoder_driver\n50 Hz"];
        }
        subgraph cluster_ctrl {
            label="process: control"; style="rounded,dashed"; color="#bbbbbb"; fontsize=9;
            ekf [label="ekf\non imu, encoders"]; ctrl [label="controller\n20 Hz"];
        }
    }
    subgraph cluster_cpu1 {
        label="core 1"; style="rounded"; color="#999999"; fontname="Helvetica"; fontsize=10;
        subgraph cluster_nav {
            label="process: navigation"; style="rounded,dashed"; color="#bbbbbb"; fontsize=9;
            lidar [label="lidar_driver\n10 Hz"]; plan [label="planner\n1 Hz, 80 ms"];
        }
    }
    plant [label="Plant\nthe Chrono robot", fillcolor="#438dd5", fontcolor="white"];

    plant -> imu [style=dashed, label="sample"]; plant -> enc [style=dashed]; plant -> lidar [style=dashed];
    imu -> ekf [label="/imu"]; enc -> ekf [label="/wheels"];
    ekf -> ctrl [label="/pose"]; ekf -> plan [label="/pose"];
    lidar -> plan [label="/scan"];
    plan -> ctrl [label="/path"];
    ctrl -> plant [label="/cmd_vel"];
}
@enddot

## The workflow: the ideal computer first, then the stack

The ideal computer stays, and the stack builds on it. A user

1. **gets the algorithm right on the ideal computer**: a `RobotApp` on the `Runner`, or the stack in its
   ideal mode, where every task takes no time, every message arrives at once, queues are unbounded
   and clocks are perfect;
2. **puts it on the stack**: the same tasks, with execution times, processes, cores, latencies and
   clocks, and sees what timing does to the behaviour;
3. **tunes and calibrates there**: priorities, rates, the placement of tasks, the gains that have to
   cope with delay;
4. **runs it on the board**, and compares the real trace with the simulated one.

Every timing model of the stack file defaults to ideal, and one switch, `"ideal": true`, ignores them
all, so the ideal and the realistic run of one configuration differ by one line. Their difference
is itself a result: what timing costs. An app written for the `Runner` moves onto the stack without a
rewrite, through `AppTask` (see below).

## The model

### Tasks and jobs

A **task** is a piece of the stack's code that runs again and again: a sensor driver, an estimator,
a planner, a controller. Every time it runs is a **job**. A task is released

- **periodically**, every `period` seconds after an `offset`, by its process's clock; or
- **by a topic**, when a message arrives on one of its triggers, as an estimator that runs on every
  IMU sample.

Each task has a **priority**, an optional **deadline**, relative to its release, and an **execution
time model**: a constant, a uniform or normal distribution with bounds, or samples measured on a
real board and replayed. The model is drawn from once per job, from the run's seed.

A job **reads its inputs when it starts and publishes its outputs when it finishes**: the code runs
at the start, and what it publishes is held until the job's execution time has been served. A job
preempted halfway still publishes only at its end. This keeps the code of a task an ordinary
function while the timing is realistic; finer models, a job split in segments that read and write
in between, can come later if an example needs them.

### Processes, executors and cores

The model follows how robots are usually built: **separate processes**, as ROS 2 runs its nodes,
with **threads inside them**. A process holds tasks and owns a clock; a crash, a restart or a priority
belongs to a process. How its tasks share threads is its **executor**:

| Executor | Behaves like | Within the process | Phase |
| -------- | ------------ | ------------------ | ----- |
| `SINGLE_THREADED` | the default ROS 2 executor, an event loop on one thread | one job at a time, in release order, never preempted by another job of the process | 2 |
| `THREAD_PER_TASK` | a thread per task, as a real-time controller is written | each task's jobs on its own thread, scheduled by the core like any other thread | 2 |
| `MULTI_THREADED` | the ROS 2 multi-threaded executor, a pool of `n` threads | up to `n` jobs at once, taken in release order | later |

A **core** runs threads. Every thread has a **scheduling policy**, and the core decides by those
policies which ready thread runs, as the Linux kernel does; the policies are described in the next
section. A thread's policy and priority come from its process, and a `THREAD_PER_TASK` process can
give each task a priority of its own. A process is **pinned** to one core; a context switch can be
given a cost.

### Scheduling policies

When several threads are ready on one core, the scheduler picks one, and decides whether a thread
that has just become ready interrupts the one running. Operating systems offer several policies; the
simulator offers those of Linux, the system of most robot computers, from the Raspberry Pi to the
Jetson, with or without the `PREEMPT_RT` patches.

| Policy | Linux | How it chooses | Interrupts the running thread? | Typical use | Phase |
| ------ | ----- | -------------- | ------------------------------ | ----------- | ----- |
| `FIFO` | `SCHED_FIFO`, priority 1 to 99 | the highest priority; among equals, the one ready first, which runs until it finishes or blocks | yes, when a higher priority becomes ready | control loops, drivers: the real-time threads | 2 |
| `ROUND_ROBIN` | `SCHED_RR`, priority 1 to 99 | as `FIFO`, but equals take turns in time slices | yes, by a higher priority, or at the end of the slice by an equal | real-time threads of equal importance | 2 |
| `NORMAL` | `SCHED_OTHER`: the fair scheduler, CFS, and EEVDF since Linux 6.6 | the thread that has had the least of its fair share of the core, the share weighted by its `nice` value, -20 to 19 | at the end of a slice, or when a thread far below its share becomes ready | everything not made real-time: what a process gets by default | 2 |
| `DEADLINE` | `SCHED_DEADLINE`, earliest deadline first, with a runtime budget per period | the earliest absolute deadline | yes, by an earlier deadline | hard real-time with known execution times | later |
| `IDLE` and `BATCH` | `SCHED_IDLE`, `SCHED_BATCH` | as `NORMAL`, with the lowest weight, or without interrupting | no | logging, background work | later |

The rules between them are those of Linux: a ready `DEADLINE` thread runs before any `FIFO` or
`ROUND_ROBIN` thread, and those before any `NORMAL` thread. So a real-time thread that never blocks
starves everything at normal priority, a mistake the simulator shows as it happens on a board.

The `NORMAL` policy is modelled, not copied: each thread accumulates a virtual runtime, its time
on the core divided by its weight, and the thread with the least runs for a slice, the scheduler's
period (by default 6 ms) shared among the ready threads, but at least a minimum granularity
(0.75 ms). That reproduces what matters for a robot: threads of equal `nice` share the core
equally, a busy planner slows a controller that is not real-time, and a `nice` value changes the
shares. The exact choices of CFS or EEVDF, which differ in the details of latency, are not
modelled.

Phase 2 also leaves out, until an example needs them:

- threads moving between cores (each process stays on its core), and core affinity masks;
- locks between tasks, and so priority inversion and priority inheritance;
- interrupts and the kernel's own threads, beyond a fixed cost per context switch;
- jobs in segments that read and write in between.

### Topics and messages

Tasks talk only through **topics**, typed: `Topic<ImuSample>`, `Topic<Pose>`, `Topic<Path>`. A message
carries its value and

- the **stamp**: the publisher's clock when the data was produced, for a sensor the time it was read;
- the **origin**: the simulation time of the sensor reading the data came from, so that the time
  from a sensor to the motors can be measured along a chain of tasks. A task's outputs inherit the
  oldest origin of the inputs it read.

A topic has a **queue depth**, with the oldest message dropped when it is full, a **latency model**
that depends on whether publisher and subscriber share a process (a copy), a core (a context
switch), or neither (IPC or a network), and optionally a **loss rate**. A subscriber can take every
queued message or only the latest.

### Clocks

The simulator keeps the true time. Each process reads its **own clock**,
\f$ c(t) = c_0 + (1 + \rho)\,t + \epsilon \f$, with an offset \f$c_0\f$, a drift \f$\rho\f$ in ppm and an
optional read jitter \f$\epsilon\f$. Periodic tasks are released by their process's clock, so two
processes drift apart; messages are stamped with it, so a fusion task sees what a real one would.
A clock can be **corrected**, which is what a synchronisation task does, NTP or PTP style, with
messages that themselves take time on their topics.

### The plant, the sensors and the motors

The **plant** is the robot's body and world, advanced in fixed steps of `h` seconds. Before any
event at time `t` is handled, the plant has been advanced to the last step at or before `t`, so a
sensor task samples the state the plant had then. Two plants:

- the **Chrono** plant, around `CHRONO_DiffDriveRobot` and its system: the robot's dynamics, its
  contacts and its 3D world. It is the plant of the stack's examples. bitsim does not write a physics
  model of its own: Chrono is the physics engine;
- a **kinematic** differential drive robot, `KinematicDiffDriveRobot` in a `PlanarWorld`: the exact
  kinematics of the wheels, with no mass, in a world of boxes, circles and an occupancy grid. It is
  not a model of the robot's dynamics. It exists for the tests of the simulator, since CI builds
  bitsim without Chrono, and for the first example, on the ideal computer.

**Simulated sensors are written once.** Sensor backends become two kinds: `SIM`, and the real ones,
`MQTT` and `MJPEG_HTTP`. A `SIM` backend models only the device, its rate, noise, resolution, range
and outages, and asks a **world** for the truth:

- the pose, velocity, acceleration and angular velocity of the body it is mounted on;
- ray casts, for range sensors: the lidar, infrared and ultrasonic sensors;
- what else a device needs, such as the geodetic origin for a GPS, or the image for a camera.

The plant provides the world: the Chrono plant from the Chrono system and its collision shapes, the
kinematic plant from its state and its planar world. So the same simulated lidar works with
or without Chrono, and changing the physics never touches a sensor. Today's `CHRONO_` backends become
the Chrono implementation of the world, and the existing `SIM_` backends, which are handed the
truth, take it from the world instead.

Sensors are read by **sensor tasks**: a task that reads a `SensorBase`, by name from the robot's
`SensorManager`, and publishes its values. The robot file still gives each sensor its rate; the stack
file can override it. Motors are commanded by subscribing the robot to a topic: a velocity command
is applied to the plant when it is delivered, so the time a command takes to reach the motors is
part of the model.

### Events, in order

At each time, the simulator handles, in this order: advancing the plant; jobs finishing, which
publish; deliveries of messages, which may release triggered tasks; periodic releases; and then on
every core, the choice of the job to run. Equal times are ordered by a sequence number, so a run is
the same every time.

### What a run reports

- **a trace**: every release, start, preemption, resumption, finish, deadline miss, publication,
  delivery and drop, with times, to a CSV file, and a script that draws it as a Gantt chart;
- **per task**: response times (min, mean, max, percentiles), release jitter, deadline misses,
  utilisation;
- **per topic**: latency, queue lengths, drops;
- **per chain** (sensor to motors, declared in the stack file): end-to-end latency and data age;
- **per core**: load;
- and, through observers as today, the robot's behaviour: the true pose, the tracking error,
  collisions.

## How it looks in code

A task, as a sketch (the calls on the estimator are simplified):

```cpp
class EkfTask final : public bitsim::runtime::Task
{
  public:
    void setup(TaskContext &ctx) override
    {
        imu_ = ctx.subscribe<ImuSample>("/imu");
        wheels_ = ctx.subscribe<WheelSpeeds>("/wheels");
        pose_ = ctx.advertise<Pose>("/pose");
    }

    void run(TaskContext &ctx) override
    {
        for (const auto &m : ctx.take(imu_))     // every IMU sample since the last job
            ekf_.predict(m.value, m.stamp);
        if (auto m = ctx.latest(wheels_))       // only the newest wheel speeds
            ekf_.update(m->value, m->stamp);
        ctx.publish(pose_, ekf_.pose());        // delivered when this job finishes
    }

  private:
    Subscription<ImuSample> imu_;
    Subscription<WheelSpeeds> wheels_;
    Publisher<Pose> pose_;
    estimation::DiffDriveEKF ekf_;              // an existing estimator, unchanged
};
```

The stack, in a file next to the robot file:

```json
{
  "ideal": false,
  "cores": [ {"name": "core0"}, {"name": "core1"} ],
  "processes": [
    {"name": "drivers", "core": "core0", "executor": "THREAD_PER_TASK",
     "policy": "FIFO", "priority": 90, "clock": {"offset": 0.0, "drift_ppm": 0.0}},
    {"name": "control", "core": "core0", "executor": "SINGLE_THREADED",
     "policy": "FIFO", "priority": 80, "clock": {"offset": 0.002, "drift_ppm": 40.0}},
    {"name": "navigation", "core": "core1", "executor": "THREAD_PER_TASK",
     "policy": "NORMAL", "nice": 0}
  ],
  "tasks": [
    {"name": "imu_driver", "type": "sensor", "sensor": "imu", "process": "drivers",
     "period": 0.005, "priority": 90, "execution": {"constant": 0.0002}, "publishes": "/imu"},
    {"name": "ekf", "type": "ekf", "process": "control", "triggers": ["/imu"],
     "priority": 80, "execution": {"uniform": [0.0005, 0.0015]}},
    {"name": "planner", "type": "planner", "process": "navigation", "period": 1.0,
     "priority": 10, "execution": {"normal": [0.08, 0.02], "max": 0.2}, "deadline": 1.0}
  ],
  "topics": [
    {"name": "/imu", "depth": 20, "latency": {"same_process": 0.0, "same_core": 0.00005,
                                              "other_core": 0.0002}}
  ],
  "chains": [ {"name": "imu_to_motors", "topics": ["/imu", "/pose", "/cmd_vel"]} ]
}
```

Tasks named by `"type"` are built by a registry, as sensors are built by type today; the
application registers its own types (`"ekf"`, `"planner"`). And the run:

```cpp
// The robot's body: the Chrono robot, in its system
chrono::ChSystemNSC system;
auto robot = std::make_shared<bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot>();
robot->load(std::filesystem::path("robot.json"));
robot->add_to_sys(system);
bitsim::runtime::ChronoPlant plant(system, robot);
bitsim::runtime::StackSimulation sim(plant, {.plant_step = 0.001, .seed = 42});
sim.load("stack.json");
sim.add_observer([&](real_t t, const auto &plant) { return log_error(t, plant.true_pose()); });
auto report = sim.run(60.0);
report.write_trace("trace.csv");
std::cout << report.summary();
```

An existing `RobotApp` runs in it unchanged through an adapter, `AppTask`: its `on_sensors()` is
triggered by the sensor topics and its `step()` is a periodic task, so an application written for the
`Runner` can be given execution times and a process without a rewrite.

## Running the same tasks for real

The tasks only see a `TaskContext`; so a second implementation can run them for real, on a board:

- **separate processes first**, as on a real robot: every process of the stack file is an operating
  system process, started by a launcher, with its executor's threads; a mode with every process as a
  thread group of one program, for debugging on a laptop, can come later;
- every thread gets the policy and priority of the stack file, with `sched_setscheduler`, and its
  process the core, with `sched_setaffinity`; real-time policies need the right limits, and a
  `PREEMPT_RT` kernel to keep their promises;
- time is the `RealTimeClock`, releases sleep;
- topics go over the existing transports: `MQTT_Transport` between processes and machines,
  `InProcessBus` within a process;
- sensors and motors are the `BoardDiffDriveRobot`'s;
- the same trace is written, from real times, so a simulated and a real run can be compared, and
  execution times measured on the board can be fed back to the simulation.

This is the last phase; the design keeps it possible by giving tasks nothing that only a simulation
has.

## Effect on the current architecture

### Components

The stack simulator belongs to the **Runtime** component, which grows from "one application, one
loop" to "a stack of tasks". It depends on Devices (sensors, the robot's IO), Models (the kinematic
models, through the plant) and Core, like the runtime today, and not on Chrono: the Chrono plant lives
with the Chrono robots, in Simulation, which already depends on the runtime. The layering of
\ref bitsim_architecture "Level 3" does not change; nothing below the runtime learns about tasks.

The other change is in **Devices**: the world interface the `SIM` backends ask for the truth. The
interface belongs to Devices, next to the sensors, and uses only Core types; its implementations
belong to whoever owns the truth, the kinematic plant in the runtime and the Chrono world in
Simulation. So Devices still depends on nothing above it, and the Chrono sensor code moves up from
Devices to Simulation, where the rest of Chrono already is.

| Part | Change | Breaks existing code? |
| ---- | ------ | --------------------- |
| `RobotApp`, `Runner`, `Clock`, `SimulationClock`, `RealTimeClock` | none; the `Runner` stays the simple case: one process, one core, no execution times | no |
| `runtime`, new | `Task`, `TaskContext`, `Topic`, `Publisher`, `Subscription`, `Message`; `StackSimulation`, its event queue, cores, processes, executors, clock models; the `Plant` interface; `AppTask`; reports and traces; the stack file and the task registry | no, all new |
| `runtime`, new | `PlanarWorld` and `KinematicDiffDriveRobot`: a `DiffDriveIO` and a world without Chrono, for tests and the first example; usable by the `Runner` too. Not a dynamics model | no |
| `sensors`, new | the world interface: the state of the body a sensor is mounted on, ray casts | no |
| `sensors/backends` | `SIM` backends for every sensor, on the world: new ones for the IMU, the lidar, the infrared and the ultrasonic sensors (the wheel encoders are the motors'); GPS, magnetometer and battery monitor take the truth from the world instead of being handed it | **yes**: the `CHRONO_` sensor backends go, and code that builds them, or calls `SIM_GPSBackend::update()`, changes. A major version |
| robot files | none: they already name the simulated backends `"SIMULATION"`, with `"CHRONO"` accepted as an old name; that name now builds the `SIM` backends | no |
| `rigid_bodies/chrono_robots`, new | the Chrono world, with the ray casts of today's `chrono_ray_cast`; `CHRONO_DiffDriveRobot` provides it to its sensors | no |
| `MQTT_`, `MJPEG_HTTP` backends | unchanged | no |
| `SensorManager` | unchanged; in a stack it is the registry of the robot's sensors, and the sensor tasks schedule the reads instead of `update()` | no |
| `rigid_bodies/chrono_robots`, new | `ChronoPlant`, around `CHRONO_DiffDriveRobot` and its system | no |
| `distributed` | the transports are reused for real execution; `LossyTransport`, which delays in wall time, is not used in simulation, where latency is simulated | no |
| `cosim` | unchanged; a plant made of coupled subsystems could later be a `CoSimulation` | no |
| `utils/concurrency` | `parallel_map` runs many stack simulations at once, to compare configurations | no |

### What changes in the pictures

- **Level 3** keeps its boxes; the Runtime box reads "RobotApp, Runner, Clock, robot IO; tasks,
  topics, stack simulation".
- **Level 4** gets a diagram of the stack: `StackSimulation` owning cores, processes, topics and a
  `Plant`; `Task` and `TaskContext` as the seam; the simulated and the real `TaskContext`.
- **The dynamic view** gets a second picture: the event queue, in place of the `Runner`'s tick loop.
- **The deployment view** shows processes and cores on the board, not one application box.
- **Configurations**: nothing new; the stack simulator needs only the core. With MQTT, real
  execution across processes; with Chrono, the Chrono plant.
- **Devices and their backends**: three kinds of backend become two, `SIM` and real; the picture's
  `CHRONO_...` box goes, and the `SIM` box points at a world, provided by a plant.
- **Rough edges**: "only the differential drive robot has an IO interface" still holds; the plant
  interface and the command topics are written so a quadrotor can follow. "Chrono-dependent and
  independent code side by side in `sensors/backends`" goes away.

### Downstream

- **bitrl** is not affected: its robot files already say `"SIMULATION"`. Later, an environment around a stack simulation would let an agent
  learn with realistic delays, a reason to keep `StackSimulation` steppable, not only runnable.
- **Python bindings** do not cover the runtime today; the stack simulator, being core-only, is a
  good candidate once it is stable.
- **bitsim_ros2**: the concepts map one to one, node to process, topic to topic, executor to
  executor, depth to QoS depth. A stack file could later be generated from, or turned into, a ROS 2
  launch description.

## Examples

A new section, `15_robot_software_stack`, one effect an example, each building on the last; no
existing example changes. The first runs on the kinematic robot, on the ideal computer; the others
on the Chrono robot.

| Example | Shows |
| ------- | ----- |
| `first_robot_app` | the `Runner` and a `RobotApp` on the kinematic robot: drive a square from odometry; an observer compares odometry and truth |
| `multi_rate_sensors` | sensor tasks at 200, 50 and 10 Hz feeding an EKF triggered by the IMU; message stamps and data age; what changes if the EKF runs at a fixed rate instead |
| `processes_and_messages` | the same stack in one process, then split in three; the latency of each topic and from sensor to motors, and the tracking error as it grows |
| `cpu_overload` | a slow planner on the controller's core, every process at the default `NORMAL` policy; deadline misses and controller jitter, and the path error they cause; then the controller made `FIFO`, the planner moved to the other core, and a single-threaded executor that makes it worse |
| `clock_sync` | two processes whose clocks drift apart; an EKF that fuses mis-stamped data; a synchronisation task that fixes it |
| `navigation_stack` | the full stack: localisation, mapping, planning, control and a mission state machine across several goals; then many configurations compared at once with `parallel_map` |
| `stack_on_the_board` | the navigation stack run for real on the board, and its trace compared with the simulated one |

## Phases

Each phase is a PR, or a few, to bitsim, with its tests; the examples come with the phase that makes
them possible.

1. **Simulated sensors written once.**
   - 1a. The world interface; `SIM` backends on it for the IMU, lidar, ultrasonic and infrared
     sensors; `PlanarWorld` and `KinematicDiffDriveRobot`, for tests and the first example. Example
     `first_robot_app` on the existing `Runner`. Nothing existing changes. bitsim PR #397.
   - 1b. The Chrono world; `CHRONO_DiffDriveRobot` gives its sensors `SIM` backends on it; the
     `CHRONO_` sensor backends go. Robot files do not change: they already say `"SIMULATION"`.
     Breaking for code that builds `CHRONO_` backends itself, a major version. The Chrono examples must give the same results as before, which their tests and
     smoke runs check.
2. **The simulator.** Tasks, typed topics, processes, the two executors, cores with the `FIFO`,
   `ROUND_ROBIN` and `NORMAL` policies, clocks, the event queue, the trace and the report, with the
   plant interface, the Chrono plant, and the kinematic plant for the tests. Tests on schedules worked out by hand: the classic
   rate-monotonic task sets whose response times are known, round-robin slices, and fair shares by
   `nice` value.
   Examples `multi_rate_sensors`, `processes_and_messages`, `cpu_overload`.
3. **Ease of use.** The stack file and the task registry, `AppTask`, chains, the Gantt chart script,
   clock correction. Examples `clock_sync`, `navigation_stack`.
4. **Real execution** on threads, processes and the board. Example `stack_on_the_board`.

## Decided

- **The robot's dynamics come from Chrono**, the 3D multibody engine. bitsim writes no physics model of
  the robot's body; the kinematic robot is for tests and the first example only.

- **Name and place**: `bitsim::runtime`, in `src/bitsim/runtime`. One runtime, of which the `Runner`
  is the simple case.
- **Typed messages**: `Topic<T>` with C++ message types; the types a stack file names are registered,
  as sensor types are.
- **Separate processes**, with threads inside them, as the model and as the first way to run for
  real.
- **Scheduling in phase 2**: the `FIFO`, `ROUND_ROBIN` and `NORMAL` policies, the `SINGLE_THREADED` and
  `THREAD_PER_TASK` executors, processes pinned to cores. `NORMAL` is in phase 2 because it is what an
  ordinary process on a board gets; without it the simulator would show only boards configured for
  real time.

- **The ideal computer stays**: the `Runner`, and an ideal mode of the stack, one switch in the stack
  file. The workflow is ideal first, then the stack (see above).
- **Tasks reach the robot only through topics**, sensor topics in, a command topic out, so the stack
  simulator is independent of the kind of robot; the IO interfaces stay, templated per kind of
  robot, for the `Runner` and for real execution.
- **Two kinds of sensor backend**, `SIM` and real: simulated sensors ask a world for the truth, and the
  `CHRONO_` backends become the Chrono world.

## Decisions to make

None left from the first review. New ones will be added here as the phases go.
