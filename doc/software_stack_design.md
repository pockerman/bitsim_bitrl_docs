\page bitsim_software_stack_design Design note: simulating a robot's software stack

**Status: phases 1 to 3 are built (bitsim 18.0.0 to 22.1.0), 4a, a stack run for real on the
threads of one program (22.1.1), and 4b, its processes as real ones. 4c, the board, is still to come.
What a user needs is in \ref bitsim_software_stack_guide "the guide"; the
rest of this note is the design, and the record of what changed on the way. When the architecture
page is updated, its parts move there.**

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

- **The robot interface** is the boundary between the robot's software and the robot, its hardware
  abstraction layer, in the role of a ROS 2 `hardware_interface`. `RobotInterfaceBase` holds what
  every robot has: its sensors, `sync(t)`, the moment software and robot exchange data, `is_ready()`
  and `stop()`. An interface per kind of robot adds how it is commanded and what it knows of itself:
  `DiffDriveInterfaceBase` adds `set_velocity(v, ω)`, which the robot turns into wheel speeds, and
  `odometry()`, the pose integrated from the wheel encoders, never the true pose, which a real robot
  does not know. Behind it, `CHRONO_DiffDriveRobot` simulates the robot and `BoardDiffDriveRobot`
  talks to the real one; the software cannot tell which.
- **The `RobotApp`** is the robot's software. It is templated on the interface,
  `RobotApp<RobotInterface>`, so other kinds of robot can follow the differential drive.
- **The `Runner`** runs the app: `setup()` once; then at every tick it asks the robot's
  `SensorManager` which sensors are due, which reads them, and passes those just read to
  `on_sensors()`, where the app **processes** the readings, an estimator update or a line found in an
  image; every control period it calls `step()`, where the app **decides and commands** the
  actuators through the interface; `teardown()` at the end. Sensing and control are split because
  they run at different rates. Observers see the robot after every tick, for what only the
  simulation knows.
- **The `Clock`** gives the time and does the waiting: in a simulation, waiting steps the simulation.

Three examples use the runtime: `sim_to_board_line_following`, `chrono_lidar_mapping` and
`first_robot_app`, the first of the section on software stacks. `first_robot_app` drives a square
from odometry on the Chrono robot; with `--render` it shows the run in a window, and with `--trace`
it prints every tick: the clocks, the sensors read, and what each `step()` decided from, commanded
and took. The others write their own loop.

**Simulated sensors are written once** (phase 1). A simulated sensor asks a **world** for the truth,
`worlds::WorldBase`: the state of a body, ray casts, the floor's reflectance and gravity. Where a
sensor sits is a `worlds::SensorMount`, a world and the name of one of its bodies. The `SIM`
backends of the IMU, lidar, ultrasonic and infrared sensors work on any world;
`worlds::CHRONO_World` is the world of a Chrono system, and `CHRONO_DiffDriveRobot` puts its chassis
in one and builds its sensors on it. The `CHRONO_` sensor backends are gone. The GPS, magnetometer
and battery monitor `SIM` backends are still handed the truth by whoever runs the simulation; they
move onto the world when an example needs them.

**The stack simulator exists** (phases 2 and 3). `runtime::StackSimulation` runs tasks on cores,
in processes, exchanging typed messages, each process with its own clock, against the Chrono robot.
It is built from C++ or read from a stack file; it reports chains from a sensor to the motors;
clocks can be corrected, by NTP style tasks over topics; and a `DiffDriveApp` written for the
`Runner` runs on it as tasks. The section `15_robot_software_stack` shows it one effect an example.

The `Runner` still models an ideal computer:

| On a real robot | In the `Runner` |
| --------------- | --------------------- |
| tasks in several threads and processes | one loop, one thread |
| computing takes time; tasks delay and preempt each other | `on_sensors()` and `step()` take no simulated time; `first_robot_app` measures their wall-clock time, about a microsecond |
| messages between tasks have latency, queues and losses | the application reads the sensors directly, at once |
| each process has its own clock, offset and drifting | one perfect clock |
| late tasks, old data, dropped messages | a count of skipped ticks |

The ideal computer is worth keeping: it is the quickest way to get an algorithm right. The stack
simulator is the step after it, the same software on a realistic computer.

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
engine bitsim already uses: bitsim does not model the physics of the body itself. The tests of the
simulator, which run where Chrono is not built, need no robot for the scheduling, and a small fake
plant, written in the tests, for the rest.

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

Every timing model defaults to ideal: a task takes no time, a topic has no latency and loses
nothing, a clock is perfect. So a stack built without timings is the ideal computer. A stack file's
switch, `"ideal": true`, ignores them all, so the ideal and the realistic run of one configuration
differ by one line. Their difference is itself a result: what timing costs. An app written for the
`Runner` moves onto the stack without a rewrite, through `DiffDriveAppTasks` (see below).

## The model

### Tasks and jobs

A **task** is a piece of the stack's code that runs again and again: a sensor driver, an estimator,
a planner, a controller. Every time it runs is a **job**. A task is released

- **periodically**, every `period` seconds after an `offset`, by its process's clock; or
- **by a topic**, when a message arrives on one of its triggers, as an estimator that runs on every
  IMU sample.

Each task has a **priority**, a **deadline**, relative to its release, and an **execution time
model**: a constant, a uniform or normal distribution with bounds, or samples measured on a real
board and replayed. The model is drawn from once per job, from the run's seed. A deadline of 0, the
default, is the period; a task released only by topics then has none. A job unfinished at its
deadline is a `DEADLINE_MISS` in the trace, and goes on running. A task given no code only takes
time on its core: the load of a mapper or a vision task.

As built (phase 2): `TaskConfig` holds the name, the process, the period and offset, the triggers,
the deadline, the priority and the model; `ExecutionTimeBase::create()` builds a model from JSON,
`{"constant": c}`, `{"uniform": [min, max]}`, `{"normal": {"mean", "std_dev", "min", "max"}}` or
`{"samples": [...]}`, and `ExecutionTimeBase::register_type()` adds new ones.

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
give each task a priority of its own; a task of a `NORMAL` process takes none. A process is
**pinned** to one core. Context switches are counted, per core, but cost nothing yet.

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
- interrupts, the kernel's own threads, and the cost of a context switch;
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

As built (phase 2): a message is a `Message<T>`, with its data shared between subscribers, its
`stamp`, its `origin` and a sequence number; a `TopicConfig` gives the depth, the three latencies,
constant, and the loss. A task subscribes and advertises in `setup()`, through its
`TaskContextBase`; in `run()`, `take()` gives every message queued since the last job and
`latest()` the newest, kept for the next job if nothing newer comes.

### Clocks

The simulator keeps the true time. Each process reads its **own clock**,
\f$ c(t) = c_0 + (1 + \rho)\,t + \epsilon \f$, with an offset \f$c_0\f$, a drift \f$\rho\f$ in ppm and an
optional read jitter \f$\epsilon\f$. Periodic tasks are released by their process's clock, so two
processes drift apart; messages are stamped with it, so a fusion task sees what a real one would.
A clock can be **corrected**, which is what a synchronisation task does, NTP or PTP style, with
messages that themselves take time on their topics.

As built (phase 2): a process's `ClockConfig` gives the offset, the drift in ppm and the jitter, and
`ProcessClock` reads it.

As built (phase 3, #429): a task corrects its process's clock with
`TaskContextBase::correct_clock()`, a `ClockCorrection` of a step and a change of rate in ppm. As
what a job publishes, the correction takes effect when the job finishes. The clock is a line in
pieces and keeps them all, so `ProcessClock::at(t)` gives what it showed at any time of the run.
The process's periodic tasks are timers on its own clock: after a correction they are released by
the corrected clock, so a step forward skips the releases it jumps over and a step back delays the
next. A message also carries `received`, the subscriber's clock when it arrived, the receive stamp a
network stack gives a packet. NTP over topics is three tasks, in `runtime/clock/tasks/`:
`ClockSyncRequestTask`, periodic, sends requests stamped \f$t_1\f$; `ClockSyncServerTask`, woken by
them, answers with \f$t_2\f$, their arrival, and \f$t_3\f$; `ClockSyncClientTask`, woken by the
answers, measures \f$\theta = ((t_2 - t_1) + (t_3 - t_4)) / 2\f$ and steps the clock by it, and with
`correct_rate` also changes its rate by the drift measured since its last step. The client drops an
answer to a request sent before its last correction, which would measure that correction too.

### The plant, the sensors and the motors

The **plant** is the robot's body and world, advanced in fixed steps of `h` seconds. Before any
event at time `t` is handled, the plant has been advanced to the last step at or before `t`, so a
sensor task samples the state the plant had then.

The plant is the **Chrono** plant, `runtime::CHRONO_DiffDrivePlant`, around `CHRONO_DiffDriveRobot`
and its system: the robot's dynamics, its contacts and its 3D world. `PlantBase` has one function,
`step(h)`, and `StackSimulation::set_plant(plant, h)` gives the simulation its plant and step. bitsim does not write a physics model of its own:
Chrono is the physics engine. The tests of the simulator use a fake plant written in the test file,
as `test_sim_sensors` uses a fake world, a room of four walls; there is no plant without Chrono in the
library.

The plant's sensors are simulated as in phase 1: `SIM` backends on the plant's world, here the
robot's `CHRONO_World`. So changing the physics never touches a sensor.

Sensors are read by **sensor tasks**: `SensorTask` reads a `SensorBase`, one of the robot's, when its
job starts, and publishes a `sensors::SensorReading`, stamped by its process's clock. The task's
period, not the sensor's, decides when it is read. The odometry is a task too,
`DiffDriveOdometryTask`. The motors are driven by a task, `DiffDriveCommandTask`, usually triggered by
`/cmd_vel`, which applies the newest `control::cmds::DiffDriveVelocityCmd` when its job starts. So
the time a command takes to arrive and to be scheduled is part of the model, and the motor driver is
a task like the others, with a priority and an execution time.

### Events, in order

At each time, the simulator handles, in this order: advancing the plant; jobs finishing, which
publish; time slices ending; deliveries of messages, which may release triggered tasks; deadlines
passing; periodic releases; and then on every core, the choice of the job to run. Times are kept in
whole nanoseconds, so periodic releases do not drift and results worked out by hand come out
exactly. Equal times are ordered by a sequence number, so a run is
the same every time.

### What a run reports

- **a trace**: every release, start, preemption, resumption, finish, deadline miss, publication,
  delivery, drop and loss, with times, to a CSV file, and a script that draws it as a Gantt chart;
- **per task**: response times (min, mean, max, percentiles), release jitter, deadline misses,
  utilisation;
- **per topic**: latency, queue lengths, drops;
- **per chain** (sensor to motors, declared in the stack file): end-to-end latency and data age;
- **per core**: load;
- and, through observers as today, the robot's behaviour: the true pose, the tracking error,
  collisions.

As built (phase 2): `StackReport` holds the trace, `write_trace()` writes it, and per task, topic
and core the statistics above, except release jitter, which is the start delay. `chart()` draws a
text Gantt chart of an interval, and `summary()` a table of every task, core and topic. Per task it
also keeps the age of the data behind each input.

As built (phase 3, #427, #429): a **chain** is a path of topics, `/imu`, `/pose`, `/cmd_vel`, given
by `add_chain(ChainConfig)` or the stack file's `"chains"`. A message on its first topic is a
reading; a job that reads chain messages passes the oldest and the newest reading behind them to
what it publishes on the next topic; a read of the last topic is an end. The **end-to-end latency**
of a reading is from the reading to the first end whose newest reading is as new as it or newer, so
a reading overtaken by a newer one, dropped or skipped by a `latest()`, counts the wait: the
reaction time of the literature on cause-effect chains. The **data age** of an end is from the
oldest reading behind it to the read. `StackReport::chains` gives them, with mean, maximum and
percentiles, and `summary()` a table of chains when there are any. A chain's links are checked
when the run starts, once the tasks have subscribed and advertised. `StackReport::processes` gives
each process's clock, and the summary a table of the corrections when a clock was corrected. The
**Gantt chart** is `bitsim.stack_trace`, plain Python in the bitsim package, which needs no
bindings: it reads the trace's CSV and draws a lane per task, running in its core's colour, ready
in grey, missed deadlines in red; `python -m bitsim.stack_trace trace.csv --output gantt.png`.
Observers of the robot during a run are not built: the caller reads the robot between two
`run_until()`.

## How it looks in code

A task, as built (the calls on the estimator are simplified):

```cpp
class EkfTask final : public bitsim::runtime::TaskBase
{
  public:
    void setup(TaskContextBase &context) override
    {
        imu_ = context.subscribe<SensorReading>("/imu");
        odometry_ = context.subscribe<DiffDriveInterfaceBase::Pose>("/odom");
        pose_ = context.advertise<Pose>("/pose");
    }

    void run(TaskContextBase &context) override
    {
        for (const auto &m : context.take(imu_))    // every IMU sample since the last job
            ekf_.predict(m.value(), m.stamp);
        if (const auto m = context.latest(odometry_)) // only the newest odometry
            ekf_.update(m->value(), m->stamp);
        context.publish(pose_, ekf_.pose());       // leaves when this job finishes
    }

  private:
    Subscription<SensorReading> imu_;
    Subscription<DiffDriveInterfaceBase::Pose> odometry_;
    Publisher<Pose> pose_;
    estimation::DiffDriveEKF ekf_;                 // an existing estimator, unchanged
};
```

The stack, as built today, in C++: cores, topics, the plant, processes, and tasks with their code.

```cpp
// The robot's body: the Chrono robot, in its system
chrono::ChSystemNSC system;
bitsim::systems::setup_chrono_system(system);
bitsim::worlds::add_chrono_ground(system, bitsim::worlds::ChronoGroundConfig{});
auto robot = std::make_shared<bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot>();
robot->load(bitsim::consts::build_robot_file_path("bitsim_diff_drive_robot.json"));
robot->add_to_sys(system);

ProcessConfig drivers{"drivers", "core0", Executor::THREAD_PER_TASK, SchedulingPolicy::FIFO, 90};
TaskConfig imu_driver;
imu_driver.name = "imu_driver";
imu_driver.process = "drivers";
imu_driver.period = 0.005;
imu_driver.priority = 90;
imu_driver.execution = ExecutionTimeBase::create(json::parse(R"({"constant": 0.0002})"));

StackSimulation sim({.seed = 42});
sim.add_cores({"core0", "core1"})
    .add_topic({"/imu", 20, 0.0, 0.00005, 0.0002})
    .set_plant(std::make_shared<CHRONO_DiffDrivePlant>(system, robot), 0.005)
    .add_process(drivers)
    .add_task(imu_driver, std::make_shared<SensorTask>(robot->sensors().get("IMU"), "/imu"));
// ... the other processes and tasks

const auto report = sim.run(60.0);
report.write_trace("trace.csv");
std::cout << report.summary();
```

`run_until(t)` advances the simulation in steps instead, so a caller can stop it when the robot is
done, and `report()` gives the report so far. The examples of phase 2 read their parameters, the
timings, the policies and the runs, from a JSON file of their own, which `--config` replaces.

**The stack in a file** (phase 3, #425). The same stack, and more, as the examples
`end_to_end_latency`, `clock_sync` and `navigation_stack` read it:

```json
{
  "ideal": false,
  "cores": ["core0", "core1"],
  "plant_step": 0.005,
  "processes": [
    {"name": "drivers", "core": "core0", "executor": "THREAD_PER_TASK",
     "policy": "FIFO", "priority": 90},
    {"name": "control", "core": "core0", "executor": "SINGLE_THREADED",
     "policy": "FIFO", "priority": 80, "clock": {"offset": 0.002, "drift_ppm": 40.0}},
    {"name": "navigation", "core": "core1", "executor": "THREAD_PER_TASK",
     "policy": "NORMAL", "nice": 0}
  ],
  "topics": [
    {"name": "/imu", "depth": 20,
     "latency": {"same_process": 0.0, "same_core": 0.00005, "other_core": 0.0002}}
  ],
  "tasks": [
    {"name": "imu_driver", "process": "drivers", "type": "sensor", "sensor": "IMU",
     "publishes": "/imu", "period": 0.005, "priority": 90, "execution": {"constant": 0.0002}},
    {"name": "ekf", "process": "control", "type": "ekf", "triggers": ["/imu"],
     "execution": {"uniform": [0.0005, 0.0015]}},
    {"name": "planner", "process": "navigation", "period": 1.0, "deadline": 1.0,
     "execution": {"normal": {"mean": 0.08, "std_dev": 0.02, "min": 0.04, "max": 0.2}}}
  ],
  "chains": [ {"name": "imu_to_pose", "topics": ["/imu", "/pose"]} ]
}
```

`"topics"` and `"chains"` are optional; a topic not listed has the defaults. A key an entry does not
take is an error that names the entry and the keys it takes, so a misspelt `"perido"` is not
silently ignored. The readers of each configuration are public, in `stack_file.h`. Tasks named by
`"type"` are built by the `TaskRegistry`, as sensors and execution-time models are built by type,
and each type declares its own keys; a task with no type, the planner above, only takes time on its
core. The library registers

| `"type"` | Its keys | Task |
| -------- | -------- | ---- |
| `sensor` | `sensor`, `publishes` | `SensorTask` |
| `diff_drive_odometry` | `publishes` | `DiffDriveOdometryTask` |
| `diff_drive_command` | `subscribes` | `DiffDriveCommandTask` |
| `clock_sync_request` | `request`, `client` | `ClockSyncRequestTask` |
| `clock_sync_server` | `request`, `response` | `ClockSyncServerTask` |
| `clock_sync_client` | `response`, `client`, `correct_rate` | `ClockSyncClientTask` |
| `diff_drive_app_sensors` | `app`, `subscribes` | a sensor task of a `DiffDriveAppTasks` |
| `diff_drive_app_step` | `app`, `odometry`, `command` | the step task of a `DiffDriveAppTasks` |

and an application registers its own (`"ekf"` above) with `TaskRegistry::register_type()`. What
JSON cannot describe, the robot, the plant and the applications, comes in a `StackContext`:

```cpp
StackContext context;
context.robot = robot;
context.plant = std::make_shared<CHRONO_DiffDrivePlant>(system, robot);
context.apps["navigation"] = std::make_shared<DiffDriveAppTasks>(app, robot);

auto sim = StackSimulation::from_file("stack.json", context, {.seed = 42});
const auto report = sim.run(60.0);
const auto ekf = sim.task<EkfTask>("ekf"); // a task the file built, by its name
```

**A `RobotApp` on the stack** (phase 3, #431). `DiffDriveAppTasks`, the adapter this note called
`AppTask`, makes the tasks of a `DiffDriveApp` written for the `Runner`, unchanged:

- **sensor tasks**, `sensor_task(topics)`, woken by their topics. For each reading that arrived, in
  arrival order, the task puts its values back in the sensor, `SensorBase::set_values()`, and calls
  `on_sensors({sensor}, stamp)`: `t` keeps the `Runner`'s meaning, the time the sensor was read. An
  app can have several, each with its own topics and execution time, as a program has a thread per
  sensor: a scan then costs what a scan costs, and an IMU sample what a sample costs.
- **the step task**, `step_task({odometry, command})`, periodic with the app's control period. It
  calls `step()` with a robot over topics: `odometry()` is the newest pose that arrived, and
  `set_velocity()` and `stop()` publish a `DiffDriveVelocityCmd`. The robot can be commanded only in
  a job.

Once the app is `done()`, its tasks no longer call it. A `SensorReading` names its sensor, so a sensor
task needs only its topics. The adapter is for the differential drive, since its robot over topics is
a `DiffDriveInterfaceBase`; another kind of robot gets its own.

## Running the same tasks for real

A task only sees a `TaskContextBase`, so something other than the simulation can run it. Three steps:
threads in one program (4a, built), the stack's processes as processes of the operating system (4b),
the board (4c).

### 4a. Threads in one program, as built

`StackRunner` takes the stack of a `StackSimulation`, the same `add_` methods, stack file and tasks,
and runs it in real time: a thread per task, or one for a `SINGLE_THREADED` process. Its report is a
`StackReport`, so a real run and a simulated one are compared like two simulated ones.

What does not depend on simulated time moved out of the simulation, into `impl::StackModel` and
`impl::TaskContext`: what may be added, how a message is stamped, queued and dropped, how origins and
chains pass from what a job reads to what it publishes, the statistics. The simulation and the
runner differ in what decides when things happen: an event queue, or threads.

| In the stack file | In a simulation | In a `StackRunner` |
| ----------------- | --------------- | ------------------ |
| `"execution"` | the time a job takes | not used, the job's CPU time is measured; a task without code computes for that long, and with `emulate_execution` so does one with code |
| topic `"depth"` | kept | kept |
| topic `"latency"`, `"loss"` | modelled | not used: a topic is a queue in memory |
| process `"clock"` | modelled | not used: every process reads the computer's steady clock. `correct_clock()` works, for that process |
| `"core"`, `"policy"`, `"priority"`, `"nice"` | modelled | checked, not applied: 4b |
| `"plant_step"`, a plant | steps the robot | the step is not used, and a plant is an error |
| `"ideal": true` | no times, latencies or errors | an error |

A periodic job counts as released when it was due, however late its thread woke; so the wake-up delay
is part of its response time, and its deadline is counted from when it was due.

`TaskStats::execution_times` holds the CPU time of every job, and `SampledExecutionTime` replays it.
That closes the loop: guess, simulate, run for real, simulate with what was measured.

### 4b. The stack's processes as real ones, as built

Processes, and not threads, are what runs on a robot: one that crashes does not take the others with
it, each can be restarted or given its own rights, and nothing is shared but messages. 4b makes the
processes of the stack file real, on one computer, and applies the file's scheduling.

#### Applying the scheduling

A thread gets its process's policy and priority, or its task's priority, with
`pthread_setschedparam()`, its nice value with `setpriority()`, which on Linux is a thread's own, and
its core with `sched_setaffinity()`. This does not need processes: it goes into the `StackRunner`
first, where it can be tested alone.

- **Which CPU is `"core1"`?** The file's cores are names. An entry of `"cores"` gets an optional key,
  `{"name": "core1", "cpu": 3}`, which the simulation ignores. Asked to apply the scheduling, a run
  needs a `"cpu"` for every core that has a process, two cores cannot have the same, and each must
  exist.
- **All or nothing.** A run that cannot apply what the file says throws before it starts, and names
  what is missing: the priority limit (`RLIMIT_RTPRIO`), the CPU. Falling back to the normal policy
  would give numbers that look like the file's and are not. An option turns the scheduling off, as in
  4a, and stays the default: an ordinary account may not use real-time policies, a CI runner
  neither.
- **What the system still does its own way**: `ROUND_ROBIN`'s slice and the `NORMAL` policy's
  latency and granularities are settings of the kernel for the whole computer; the values of a
  `CoreConfig` stay the simulation's. Linux also stops real-time threads after 0.95 s of each second
  (`sched_rt_runtime_us`), which the simulation does not model: a stack that overloads a core under
  `FIFO` leaves the threads below it a little time in a real run, and none in a simulated one.

#### Messages between processes

In one program a message is a pointer. Between two it is bytes, so its type needs a name, and to write
and read itself as JSON, with the members `to_json()` and `from_json()`:

```cpp
MessageRegistry::register_type<DiffDriveVelocityCmd>("diff_drive_velocity_cmd");
```

A type without them is registered with two functions that do it.

- It is a registry, as for task types and sensor types: the library registers its own messages (the
  sensor readings, the pose in 3D, the odometry of a differential drive, its command, the clock
  synchronisation), an application its own.
- The bytes are MessagePack, through JSON, as `StateMessage` already does in `distributed`.
- **Only a topic that crosses processes needs it.** Between tasks of a process a message stays a
  pointer. A topic that crosses with a type not registered is an error when the stack starts, naming
  the topic and the type, so no example of today needs a change to run in a `StackRunner`.
- Around the value goes what the model needs on the other side: the topic, the type's name, the
  stamp, the origin, the time it left, its number, and its chains' marks. The task code sees the same
  `Message<T>`.
- A message's number is its topic's in the simulation. With publishers in two processes no one counts
  for both: a number is then the publisher's own.

#### The transport

`distributed::Transport` is what is needed: send bytes to the other participants, receive theirs.
Each process of the stack is a participant, and drops the messages of topics it does not subscribe to
by the topic's name, before decoding the value.

A run should use what the robot's stack uses, or it measures something else. So the transport is part
of the stack file, and **MQTT is the default**: it is what bitsim's boards speak, and it reaches other
computers later. A Unix socket is there for a stack that uses sockets, and for a computer without a
broker:

```json
"transport": {"type": "mqtt", "broker": "tcp://localhost:1883"}
"transport": {"type": "unix_socket"}
```

| `"type"` | Class | Needs | One way, idle computer: median, 95 % |
| -------- | ----- | ----- | ------------------------------------- |
| `"mqtt"`, the default | `MQTT_Transport`, there already | a broker running, and bitsim built with MQTT | 0.63 ms, 0.78 ms |
| `"unix_socket"` | `UnixSocketTransport`, new in `distributed` | nothing: also for the tests of the core build | 0.12 ms, 0.15 ms |

Measured on a laptop, 1000 messages of 200 bytes at 200 Hz between two processes on a core each, the
broker on a third. Both had single messages of 14 to 43 ms, on a system without real-time policies.
With busy programs of normal policy on its core the broker was not slower but faster, 0.18 ms at the
median: the core no longer went to sleep between messages. In a stack that sends both ways, a broker
as installed was far slower: see what 4b taught, below. What a `FIFO` thread on the broker's core
does to it was not measured; by its policy, it holds the broker back for as long as it runs.

- The types are a registry, as the tasks' are: `MessageTransportRegistry::register_type()` adds another. A
  type has its own keys, and a misspelt one is an error.
- One transport serves the whole stack. Inside a process a topic stays a queue in memory, whichever it
  is. The simulation ignores the entry, as a `StackRunner` with all the processes in one program does:
  the simulation's latencies are the topics' own.
- The transport is made in each child, since an MQTT client starts threads, and each run has a name of
  its own on the broker, so that two runs do not hear each other.
- The broker is not started by the launcher. Without one, or in a build without MQTT, the run throws
  before it starts, and says so; it does not change to a socket by itself. The broker is a process the
  stack file does not describe, and its time is part of the latencies measured.

Each process has one more thread, which receives and hands each message to the queues of its tasks. It
has the highest priority of the process's threads, since a message it does not take in time delays
the task that waits for it. The simulation has no such thread: its cost is in the topic's latency. A
message can be lost, on MQTT at quality of service 0 or in a socket whose reader does not keep up; the
sender never waits. The gaps in a publisher's numbers count them, in `TopicStats::n_lost`.

#### The launcher

```cpp
int main()
{
    register_my_types();
    const auto launcher = StackLauncher::from_file(
        "stack.json", [](const std::string &process) { return make_context(process); });
    const auto report = launcher.run(10.0);
}
```

The launcher reads the stack file, starts a process for each of the file's, and gives back one
report. In each, a `StackRunner` runs that process's tasks.

- **Started by `fork()`, before the program has other threads.** The child has what the program
  registered and needs no arguments; a separate program for each process would need the task types in
  each. `fork()` copies only the thread that calls it, so a program that has started others, by
  connecting to a robot, for example, would leave locks no one releases: the launcher refuses to
  start then. It looks again for 0.2 s first: Linux lists a thread for a moment after it was joined.
- **The robot is made in the process that uses it.** So the launcher takes a function that makes the
  context for a process, called in the child, and not a context. It gives the drivers the robot and
  the rest nothing.
- **Starting together.** Each child sets up its tasks and tells the launcher what they publish and
  read, with the types' names, on a socket pair to the launcher and not on the transport. The launcher checks what a runner checks alone, the types on each
  topic and the links of each chain, over the whole stack. Then it gives every child the same time 0
  on the computer's steady clock, which all processes share, a little ahead.
- **One report.** At the end each child sends its report. The tasks, cores and topics are put
  together and the traces merged by time, which one clock allows. A chain that crosses processes is
  counted by the launcher: a child notes when readings enter and when an end is reached, and the
  launcher plays these back in time order through the rules of the simulation.
- **When a process dies**, the launcher stops the others and throws, naming the process and what
  ended it, an exception's text or a signal. The others end their runs in order, so that a drivers'
  process can stop its motors; one that has not ended after 5 s is killed, as is one that hangs at the
  end of a run. Restarting it is a later option. If the launcher dies,
  the children are ended too (`PR_SET_PDEATHSIG`): none is left driving a robot.
- **Ctrl-C** ends the run as `StackRunner::stop()` does, with a report. The launcher takes it, and
  the processes ignore it, though a terminal sends it to them all.

#### What a run gives back to the simulation

The execution times, as in 4a, and now the topics' latencies, measured from leaving one process to
arriving in the other. A `TopicConfig` has one latency for each place; the median of those measured is
the first estimate.

#### The PRs

1. **Scheduling in the `StackRunner`**: `"cpu"`, the option, the threads' names. Tests of the checks,
   and of pinning and nice values, which need no rights; the real-time policies are tested where the
   limits allow them and skipped elsewhere, saying so. No example of its own.
2. **Messages and transport**: `MessageRegistry`, the library's types, `"transport"` and its
   registry, `UnixSocketTransport`, and a `StackRunner` that runs one process of a stack over a
   `Transport`. The same tests run over both transports, the MQTT ones where there is a broker.
3. **The launcher**: `StackLauncher`, the merged report, the failures. Example `stack_in_processes`: the
   stack of `simulated_and_real` with its processes real, its latencies measured and given to the
   simulation, over MQTT and over sockets, and a run in which one process crashes.

#### Not in 4b

Processes on several computers, whose clocks differ, so that times cannot be compared without
synchronising them first; shared memory for large messages, images above all; restarting a process.

### 4c. The board

The sensors and motors are the `BoardDiffDriveRobot`'s, made in the drivers' process. Example
`stack_on_the_board`: the navigation stack on the board, its trace next to the simulated one. For the
real-time policies to keep their promises the board needs the limits set, and a `PREEMPT_RT` kernel.

## Effect on the current architecture

### Components

The stack simulator belongs to the **Runtime** component, which grows from "one application, one
loop" to "a stack of tasks". It depends on Devices (sensors, the robot's interface) and Core, like
the runtime today, and not on Chrono: the Chrono plant lives with the Chrono robots, in Simulation,
which already depends on the runtime. As built, the Chrono plant, `CHRONO_DiffDrivePlant`, is in
`src/bitsim/runtime` and is built only with Chrono, as the Chrono robots are; the rest of the stack
simulator needs only the core. The layering of \ref bitsim_architecture "Level 3" does not
change; nothing below the runtime learns about tasks.

Phase 1 changed **Devices** and added **worlds**, in `src/bitsim/worlds`. `WorldBase` and
`SensorMount` use only Core types; the `SIM` backends in Devices depend on them and on nothing
above. The worlds without Chrono (`BoxWorld`) are core-only too; `CHRONO_World` and
`CHRONO_LineFollowingWorld` are built only with Chrono and belong with Simulation. So the Chrono
sensor code moved out of Devices, where `CHRONO_` backends sat next to the others, into the Chrono
world.

| Part | Change | Breaks existing code? | Status |
| ---- | ------ | --------------------- | ------ |
| `RobotApp`, `Runner`, `Clock`, `SimulationClock`, `RealTimeClock` | none; the `Runner` stays the simple case: one process, one core, no execution times | no | |
| `runtime`, new | `TaskBase`, `TaskContextBase`, `Publisher`, `Subscription`, `Message`; `StackSimulation`, its event queue, cores, processes, executors and clocks, in `runtime/impl`; the configurations `CoreConfig`, `ProcessConfig`, `TaskConfig`, `TopicConfig`, `ClockConfig`; `ExecutionTimeBase` and its models; `PlantBase`; `SensorTask`, `DiffDriveOdometryTask`, `DiffDriveCommandTask`; `StackReport` | no, all new | done, phase 2 |
| `runtime`, new | the stack file, `StackSimulation::from_file()`, its readers in `stack_file.h`, `TaskRegistry` and `StackContext` (#425); chains, `ChainConfig` and `ChainStats` (#427); `ClockCorrection`, `correct_clock()`, `Message::received`, the NTP tasks and `ProcessStats` (#429); `DiffDriveAppTasks` (#431) | no, all new | done, phase 3 |
| `runtime/clock`, moved | `clock.h` (`Clock`, `SimulationClock`, `RealTimeClock`) and `process_clock.h` in `runtime/clock/`, with the NTP tasks in `runtime/clock/tasks/`; types and namespace unchanged | **yes**: two include paths (#429) | done, 22.0.0 |
| `sensors` | `SensorBase::set_values()`, values taken as if the sensor had read them; `SensorReading::sensor` | no | done (#431) |
| `worlds` | `add_chrono_box_world()`, a `BoxWorld`'s walls and obstacles as fixed Chrono boxes | no | done (#431) |
| `bitsim.stack_trace`, Python | the trace read back and drawn as a Gantt chart; plain Python, no bindings | no | done (#427) |
| `control/cmds`, moved | the command messages, `DiffDriveVelocityCmd` and `RCCommand`, in `bitsim::control::cmds`: the topics' messages, apart from the controllers | **yes**: their headers and namespace moved (#421) | done, 21.0.0 |
| `systems`, new | `setup_chrono_system()`, `setup_chrono_solver()`: a Chrono system set up from a config, for the examples and the worlds | no | done (#415) |
| `utils/io` | `JSONFileReader::get_positive()` and `get_not_negative()`, checked reads for the examples' configurations (#421); `get_optional<T>()`, a value or none, for the stack file's optional keys (#425) | no | done |
| `worlds`, new | `WorldBase`, the truth a simulated sensor asks for: a body's state, ray casts, the floor, gravity; `SensorMount`, a world and a body; `CHRONO_World`, the world of a Chrono system, with the ray casts of the old `chrono_ray_cast` | no | done, 18.0.0 |
| `sensors/backends` | `SIM` backends on a world for the IMU, the lidar, the infrared and the ultrasonic sensors, with their errors in `sensor_errors.h` | **yes**: the `CHRONO_` sensor backends went, and the backends' `create()` takes a world and a body. A major version | done, 18.0.0 |
| `sensors/backends` | GPS, magnetometer and battery monitor take the truth from the world instead of being handed it | **yes**, for code that calls `SIM_GPSBackend::update()` | when an example needs it |
| robot files | none: they already name the simulated backends `"SIMULATION"`, with `"CHRONO"` accepted as an old name; both build the `SIM` backends | no | done, 18.0.0 |
| `rigid_bodies/chrono_robots` | `CHRONO_DiffDriveRobot` owns a `CHRONO_World` with its chassis and builds its sensors on it; custom sensor factories take a `RobotSensorManager::Mount` | **yes**, for custom sensor factories | done, 18.0.0 |
| `MQTT_`, `MJPEG_HTTP` backends | unchanged | no | |
| `SensorManager` | unchanged; in a stack it is the registry of the robot's sensors, and the sensor tasks schedule the reads instead of `update()` | no | |
| `runtime`, new, Chrono only | `CHRONO_DiffDrivePlant`, around `CHRONO_DiffDriveRobot` and its system; it lives in `runtime`, built only with Chrono, next to the tasks that drive it | no | done, phase 2 |
| `runtime`, new | `StackRunner`, `TaskStats::execution_times`; inside, `impl::StackModel` and `impl::TaskContext`, shared with the simulation, whose errors now start with "Stack:" | no | done, 4a (22.1.1) |
| `runtime`, new | `"cpu"` in a `CoreConfig`, `MessageRegistry`, `MessageTransportRegistry` and the stack file's `"transport"`, `StackLauncher` | no | done, 4b |
| `distributed` | `MQTT_Transport`, unchanged, is a stack's default transport; `UnixSocketTransport`, new, the other. `LossyTransport`, which delays in wall time, is not used in simulation, where latency is simulated | no | done, 4b |
| `cosim` | unchanged; a plant made of coupled subsystems could later be a `CoSimulation` | no | |
| `utils/concurrency` | unchanged: `parallel_map` runs many stack simulations at once, each with its own Chrono system, to compare configurations (`navigation_stack`) | no | done, phase 3 |

### What changes in the pictures

- **Level 3** keeps its boxes, and gets one for the worlds, between Core and Devices; the Runtime box
  reads "RobotApp, Runner, Clock, robot interface; tasks, topics, stack simulation".
- **Level 4** gets a diagram of the stack: `StackSimulation` owning cores, processes, topics and a
  `PlantBase`; `TaskBase` and `TaskContextBase` as the seam; the simulated and the real context.
- **The dynamic view** gets a second picture: the event queue, in place of the `Runner`'s tick loop.
- **The deployment view** shows processes and cores on the board, not one application box.
- **Configurations**: nothing new; the stack simulator needs only the core. With MQTT, real
  execution across processes; with Chrono, the Chrono plant.
- **Devices and their backends**: three kinds of backend became two, `SIM` and real; the picture's
  `CHRONO_...` box goes, and the `SIM` box points at a world.
- **Rough edges**: "only the differential drive robot has a robot interface" still holds; the plant
  interface and the command topics are written so a quadrotor can follow. "Chrono-dependent and
  independent code side by side in `sensors/backends`" goes away.

### Downstream

- **bitrl and bitsim_ros2 moved to bitsim 22** after phase 3; the pages of this site have not yet:
  - **bitrl**: its robot files already say `"SIMULATION"` and its `set_floor()` calls still work.
    `multi_robot_navigation` needs `euler_step`, from an earlier bitsim change;
    `mcts_line_following` needs `control::cmds::DiffDriveVelocityCmd`, in
    `bitsim/control/cmds/diff_drive/diff_drive_velocity_cmd.h`. Later, an environment around a
    stack simulation would let an agent learn with realistic delays: `StackSimulation::run_until()`
    keeps that possible.
  - **bitsim_ros2** uses `DiffDriveIO`, now `DiffDriveInterfaceBase`, and includes
    `bitsim/runtime/clock.h`, now `bitsim/runtime/clock/clock.h` (in `bitsim_diff_drive_sim.cpp` and
    `test_bridge.cpp`). It does not use the commands.
  - **This site**: the architecture pages and the maps guide still name the `CHRONO_` sensor
    backends and the old interface names.
- **Python bindings** do not cover the runtime; the stack simulator, being core-only apart from its
  plant, is a good candidate now that phase 3 has settled its interface. The Gantt chart,
  `bitsim.stack_trace`, is already Python, and needs no bindings. `bitsim.control.RCCommand`
  kept its Python name through the move to `control::cmds`.
- **bitsim_ros2**: the concepts map one to one, node to process, topic to topic, executor to
  executor, depth to QoS depth. A stack file could later be generated from, or turned into, a ROS 2
  launch description.

## Examples

A new section, `15_robot_software_stack`, one effect an example, each building on the last; no
existing example changed. The first three need no robot; the others run on the Chrono robot.

| Example | Shows | Status |
| ------- | ----- | ------ |
| `first_robot_app` | the `Runner` and a `RobotApp` on the Chrono robot: drive a square from odometry; an observer compares odometry and truth; a window, and a trace of every tick | done, phase 1 |
| `task_scheduling` | tasks on one core under `FIFO` and `ROUND_ROBIN`: the rate-monotonic set of the guide, with its response times worked out by hand, and a text Gantt chart | done, 2a |
| `processes_and_policies` | processes, executors and the `NORMAL` policy: fair shares by `nice`, a single-threaded executor holding back a job, two cores | done, 2b |
| `messages_and_clocks` | topics, latencies, queue depths, triggered tasks, and two clocks that drift apart | done, 2c |
| `multi_rate_sensors` | sensor tasks at 200, 50 and 10 Hz on the Chrono robot, an estimator triggered by the IMU; stamps and data age | done, 2d |
| `processes_and_messages` | the square-driving stack in one process, then in three on one core and on two; the latency of each topic and from the controller to the wheels | done, 2d |
| `cpu_overload` | a mapper sharing the stack's core: above the controller, below it, overloading the core, and with both processes `NORMAL`; which deadlines are missed first, and what the robot feels | done, 2d |
| `end_to_end_latency` | chains: three stack files that differ only in the controller, every 20 ms, every 20 ms 2.5 ms after the IMU, and woken by every pose; their latencies, data ages and Gantt charts. No robot | done, 3b |
| `clock_sync` | a camera process 12 ms behind the robot's clock and 150 ppm slow; a fusion task pairing each image with the IMU reading nearest its stamp; no sync, NTP steps, steps and rate, and an asymmetric path. No robot | done, 3c |
| `navigation_stack` | a navigation app, EKF, occupancy map, Theta*, pure pursuit and a mission state machine, across the warehouse to four goals, from four stack files run at once with `parallel_map`: the ideal computer, one thread with a 12 ms scan, one thread with a 60 ms scan, a thread per task | done, 3d |
| `simulated_and_real` | one stack file simulated with guessed times, run for real on threads, and simulated with the times measured. No robot | done, 4a |
| `stack_in_processes` | the same stack with real processes: their latencies over sockets and MQTT, given to the simulation, and one that crashes. No robot | done, 4b |
| `stack_on_the_board` | the navigation stack run for real on the board, and its trace compared with the simulated one | 4c |

`cpu_overload` changed from the plan: a mapper, a task with no code, takes the place of a planner,
and runs 4 and 5 show the overload under `FIFO` and `NORMAL` instead of moving the planner to
another core, which `processes_and_messages` already shows. `end_to_end_latency` was not planned:
chains needed an example of their own before `navigation_stack`, and it is the first to read stack
files. `navigation_stack` plans on the known warehouse, not on the map it builds, which it scores at
the end.

## Phases

Each phase is a PR, or a few, to bitsim, with its tests; the examples come with the phase that makes
them possible.

1. **Simulated sensors written once.** Done, bitsim 18.0.0: the worlds, `SIM` backends on them for
   the IMU, lidar, ultrasonic and infrared sensors, the Chrono robot's sensors on its `CHRONO_World`,
   the `CHRONO_` backends removed (#397); `first_robot_app`, with its window and trace (#403). The
   Chrono examples give the same results as before, except the three that close a loop on the IMU,
   whose lap ends 0.4 s sooner: Eigen and Chrono transforms differ in the last bits, and the loop
   amplifies it. Single readings agree to 1e-12.

   Phase 1 changed its plan on the way: there is no robot without Chrono (`PlanarWorld`,
   `KinematicDiffDriveRobot`), since Chrono is the physics engine and the tests can use fake worlds;
   and the two halves, 1a and 1b, became one breaking change.
2. **The simulator.** Done, bitsim 18.2.0 to 21.0.0:
   - 2a. **The core** (#405): the event queue, periodic tasks and their jobs, execution time models
     built from JSON, one core with the `FIFO` and `ROUND_ROBIN` policies, the trace, the report.
     Example `task_scheduling`.
   - 2b. **Processes** (#408): the `SINGLE_THREADED` and `THREAD_PER_TASK` executors, several cores
     with processes pinned to them, the `NORMAL` policy, the text chart. Example
     `processes_and_policies`.
   - 2c. **Topics and clocks** (#410): typed topics, stamps and origins, queue depths, latencies
     and losses, triggered tasks, a clock per process, data age. Example `messages_and_clocks`.
   - 2d. **The plant** (#412, #417, #421): `PlantBase`, `CHRONO_DiffDrivePlant`, the sensor, odometry
     and motor tasks, deadlines. Examples `multi_rate_sensors`, `processes_and_messages`,
     `cpu_overload`. On the way: the Chrono setup helpers in `systems` (#415), and the command
     messages moved to `control::cmds` (#421, breaking).

   Learnt in phase 2:
   - **A run's end pose can change with the build.** Chrono reads memory it never wrote (bitsim
     #418), so the robot's end can move by centimetres between builds of the same example, while
     the stack's numbers stay the same to the nanosecond. The examples' pages say so, and compare
     runs by the stack's numbers.
   - **Chrono costs more than the stack**: about 6 ms of computer time a step of the robot, so the
     plant steps every 5 ms; a step of 1 ms made `multi_rate_sensors` take four minutes.
   - **The examples read their parameters from JSON**, with `--config` for another file, so a run
     can be changed without compiling. The stack file of phase 3 generalises it.
3. **Ease of use.** Done, bitsim 21.1.0 to 22.1.0:
   - 3a. **The stack file and the task registry** (#425): `StackSimulation::from_file()` and
     `from_json()`, the readers in `stack_file.h`, `TaskRegistry`, `StackContext`, the `"ideal"`
     switch, `task<T>(name)`. No example: the later ones use it.
   - 3b. **Chains and the Gantt chart** (#427): `add_chain()` and `"chains"`, end-to-end latency
     and data age in the report; `bitsim.stack_trace`. Example `end_to_end_latency`.
   - 3c. **Clock correction** (#429, breaking: the clock headers moved to `runtime/clock/`):
     `correct_clock()`, `Message::received`, the NTP request, server and client tasks. Example
     `clock_sync`.
   - 3d. **A `RobotApp` on the stack** (#431): `DiffDriveAppTasks`, `StackContext::apps`,
     `SensorBase::set_values()`, `add_chrono_box_world()`. Example `navigation_stack`.

   Learnt in phase 3:
   - **A chain's latency is mostly waiting, not computing.** In `end_to_end_latency` the controller's
     work is the same in the three runs; releasing it 2.5 ms after the IMU cuts the median latency
     from 13.7 to 10.0 ms, and waking it on every pose to 3.7 ms, for four times the core.
   - **A synchronisation client is two tasks.** One periodic task reading the answers at its next
     job corrected an offset measured a period earlier, and with `correct_rate` that delay in the
     loop made the corrections oscillate. A real client is two callbacks, a timer and a socket, so
     the library's is too: the request task and the client task.
   - **An asymmetric path stays on the clock.** NTP assumes the two ways take as long; with a request
     of 3 ms and an answer of 0.5 ms, half the difference, 1.25 ms, is left, and `clock_sync` pairs
     a third of its images with the wrong IMU reading.
   - **A job's code runs when it starts**, so a long job delays what it publishes, not what it
     takes in. In `navigation_stack` a scan of 60 ms in the app's thread holds the IMU samples back
     by up to 56 ms; but in a thread per task the scan is folded into the app when its job starts,
     as with 12 ms, so runs 2 and 4 come out identical. Jobs in segments would separate them.
   - **At the robot's speed the mission barely changes**: at 0.35 m/s, delays of tens of
     milliseconds move the robot by millimetres; all four runs reach the four goals.
4. **Real execution**, see "Running the same tasks for real" above:
   - 4a. **Threads in one program.** Done, bitsim 22.1.1 (#434, #435, merged as one commit named after
     the first, so the changelog lists only the refactor): `StackRunner`,
     `TaskStats::execution_times`. Example `simulated_and_real`.
   - 4b. **Real processes** on one computer. Done: the scheduling of the stack file (#440), messages and
     transports (#442), and `StackLauncher`, with `to_json()` and `from_json()` in the reports.
     Example `stack_in_processes`.
   - 4c. **The board.** Example `stack_on_the_board`.

   Learnt in 4a:
   - **With measured times the simulation predicts the waits the stack causes.** In
     `simulated_and_real` the chain's median latency is 15.24 ms for real, 15.12 ms simulated with the
     measured times, 16.0 ms with the guesses, which were 6 to 9 times too long for the short tasks.
   - **It does not predict the system's own delay**: a sleeping thread wakes 0.1 to 0.2 ms late, 1.9 ms
     at worst, on a laptop without real-time policies. For a task of 0.02 ms that is most of its
     response.

   Learnt in 4b:
   - **A broker as installed can cost more than the stack.** In `stack_in_processes` `/imu`, every 5 ms,
     took 11 ms at the median over Mosquitto as installed, and the chain 35 ms instead of 15: it
     holds small messages back (Nagle's algorithm). With `set_tcp_nodelay true` in its configuration
     it took 0.5 ms, and over a Unix socket 0.24 ms. The first measurement, of messages one way
     only, did not show it.
   - **One latency a topic is enough** for the simulation, here: with the median of each, the chain's
     median latency is 15.31 ms, and 15.34 ms for real.

## Decided

- **The robot's dynamics come from Chrono**, the 3D multibody engine. bitsim writes no physics model of
  the robot's body, and has no robot without Chrono; tests use fake worlds and fake plants of their
  own.
- **Worlds**: `worlds::WorldBase`, what a simulated sensor asks of a world, and `worlds::SensorMount`,
  where a sensor sits: a world and one of its bodies.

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
  simulator is independent of the kind of robot; the robot interfaces stay, templated per kind of
  robot, for the `Runner` and for real execution.
- **Two kinds of sensor backend**, `SIM` and real: simulated sensors ask a world for the truth, and the
  `CHRONO_` backends became the Chrono world.
- **The other projects** (bitrl, bitsim_ros2, this site) move to the new bitsim once phase 2 is done.
- **Phase 2 as built**: the split into 2a to 2d; a deadline of 0 is the period; a task's own
  priority only in a `THREAD_PER_TASK` process with a real-time policy; the motor driver is a task;
  the command messages in `control::cmds`.
- **Examples read a JSON file of their own**, `<name>.json`, copied next to the executable, and take
  `--config <file>`.
- **4b**: a stack's processes talk over MQTT by default, or over a Unix socket, by the stack file; a
  process is started with `fork()`, and a function makes its context in it; scheduling is off unless
  asked for, and then what cannot be applied is an error; when a process dies the stack stops, and
  restarting comes later.
- **4a as built**: threads in one program before real processes, the reverse of the first plan, so that
  the runner could be tested without a launcher or a transport. Periodic tasks follow their
  process's clock with its corrections, as in the simulation.
- **Phase 3 as built**: the split into 3a to 3d; the application's own task types in the static
  `TaskRegistry`, as for sensors, with `task<T>(name)` to get them back; a misspelt key an error;
  optional keys read as `std::optional`; periodic tasks as timers on their process's clock, so they
  follow its corrections; the NTP client as two tasks; the adapter named `DiffDriveAppTasks`, several
  sensor tasks and a step task, putting the arrived values back in the robot's sensors; the clock
  code in `runtime/clock/`.

## Decisions to make

- **Timers on a monotonic clock.** On Linux a timer on `CLOCK_MONOTONIC` is slewed, never stepped;
  the simulator's periodic tasks follow their process's clock, steps included. A switch per process
  can come if an example needs it.
- **Jobs in segments**, which read and write in between, would tell a long job that takes its input
  late from one that publishes late (runs 2 and 4 of `navigation_stack`).
- **A `DiffDriveMap` without a line track.** `navigation_stack` gives its EKF a small placeholder
  track, since `DiffDriveMap` needs one; a map of obstacles alone would be a small library change.
- **The ChronoSystem wrapper** (bitsim #419), hiding Chrono's types from the examples, is discussed
  apart.

New ones will be added here as the phases go.
