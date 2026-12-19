\page bitsim_software_stack_design Design note: simulating a robot's software stack

**Status: proposal, for review. Kept locally until it is agreed and the code exists; then its
user-facing parts move to a guide and to \ref bitsim_architecture.**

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
- **efficient**: much faster than real time with a light robot model, so that many configurations
  can be compared in one sitting;
- **easy**: a stack described in a file next to the robot file, tasks written as small classes,
  and the same tasks able to run on a real board later.

## What bitsim has today, and what it lacks

\ref bitsim_architecture "The runtime" already separates the robot's code from where it runs: a
`RobotApp` sees the robot through a `DiffDriveIO` and time through a `Clock`, and a `Runner` drives it,
reading each sensor at its own rate through the `SensorManager`. Only two examples use it,
`sim_to_board_line_following` and `chrono_lidar_mapping`; the others write their own loop.

The runtime models an ideal computer:

| On a real robot | In the `Runner` today |
| --------------- | --------------------- |
| tasks in several threads and processes | one loop, one thread |
| computing takes time; tasks delay and preempt each other | `on_sensors()` and `step()` take no time |
| messages between tasks have latency, queues and losses | the application reads the sensors directly, at once |
| each process has its own clock, offset and drifting | one perfect clock |
| late tasks, old data, dropped messages | a count of skipped ticks |

Two more gaps stand in the way of examples that are quick to run:

- **Every simulated robot needs Chrono.** `DiffDriveIO` has two implementations,
  `CHRONO_DiffDriveRobot` and `BoardDiffDriveRobot`. The kinematic models in `dynamics` have no IO.
- **The IMU, lidar, infrared and ultrasonic sensors have Chrono and MQTT backends only.** Only GPS,
  magnetometer and battery monitor have `SIM_` backends, which take the truth from the simulation.

## The idea: simulate the computer, not only the robot

Add to the runtime a small **discrete-event simulator of the software**: tasks, the cores they run
on, the messages they exchange and the clocks they read, all in simulated time. Nothing runs in
parallel: the simulator keeps a queue of events in time order and handles them one by one. The
task's code itself runs instantly on the host; its **execution time is modelled**, and decides when
the task's outputs appear and what else had to wait. This is the approach of TrueTime (Lund
University) for control loops on real-time kernels and networks, and the vocabulary is the one of
ROS 2: nodes, topics, executors.

The robot's body, the **plant**, is one more participant: the simulator advances it in fixed steps,
and sensor tasks read it when they run. A kinematic model makes a run fast; Chrono makes it
physical. The software does not know which.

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
    plant [label="Plant\nkinematic or Chrono", fillcolor="#438dd5", fontcolor="white"];

    plant -> imu [style=dashed, label="sample"]; plant -> enc [style=dashed]; plant -> lidar [style=dashed];
    imu -> ekf [label="/imu"]; enc -> ekf [label="/wheels"];
    ekf -> ctrl [label="/pose"]; ekf -> plan [label="/pose"];
    lidar -> plan [label="/scan"];
    plan -> ctrl [label="/path"];
    ctrl -> plant [label="/cmd_vel"];
}
@enddot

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

A **process** holds tasks and owns a clock. How its tasks share the process is its **executor**:

| Executor | Behaves like | Within the process |
| -------- | ------------ | ------------------ |
| `THREAD_PER_TASK` | a thread per task, real-time priorities | the highest-priority ready job runs, and preempts |
| `SINGLE_THREADED` | the default ROS 2 executor, an event loop | one job at a time, in release order, never preempted |

A **core** runs processes. A process is pinned to one core; a core with several processes schedules
their ready jobs by priority, preemptively (a fixed-priority real-time scheduler), with release
order breaking ties. A context switch can be given a cost. Multi-core scheduling with migration,
earliest-deadline-first, and time slicing are left out until an example needs them.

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
sensor task samples the state the plant had then. Two plants to begin with:

- a **kinematic** differential drive robot, with the `DiffDriveKinematics` model, wheel encoders
  from the wheel speeds, and the `SIM_` sensor backends (see below) reading a 2D world, an occupancy
  grid. Fast: thousands of times real time;
- a **Chrono** plant, around `CHRONO_DiffDriveRobot` and its system, for contacts and 3D sensors.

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
  "cores": [ {"name": "core0"}, {"name": "core1"} ],
  "processes": [
    {"name": "drivers", "core": "core0", "executor": "THREAD_PER_TASK",
     "clock": {"offset": 0.0, "drift_ppm": 0.0}},
    {"name": "control", "core": "core0", "executor": "SINGLE_THREADED",
     "clock": {"offset": 0.002, "drift_ppm": 40.0}},
    {"name": "navigation", "core": "core1", "executor": "THREAD_PER_TASK"}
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
auto plant = bitsim::runtime::KinematicDiffDriveRobot::from_file("robot.json", world);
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

- every process is a real process or a thread group, every task with a thread at its priority
  (`SCHED_FIFO` where allowed) or a single-threaded executor;
- time is the `RealTimeClock`, releases sleep;
- topics go over the existing transports: `InProcessBus` within a process, `MQTT_Transport` between
  processes and machines;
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

| Part | Change | Breaks existing code? |
| ---- | ------ | --------------------- |
| `RobotApp`, `Runner`, `Clock`, `SimulationClock`, `RealTimeClock` | none; the `Runner` stays the simple case: one process, one core, no execution times | no |
| `runtime`, new | `Task`, `TaskContext`, `Topic`, `Publisher`, `Subscription`, `Message`; `StackSimulation`, its event queue, cores, processes, executors, clock models; the `Plant` interface; `AppTask`; reports and traces; the stack file and the task registry | no, all new |
| `runtime`, new | `KinematicDiffDriveRobot`: a `DiffDriveIO` and a `Plant` without Chrono; usable by the `Runner` too | no |
| `sensors/backends`, new | `SIM_` backends for the IMU, the wheel encoders, the 2D lidar and the range sensors (ray casts on an occupancy grid), so a robot without Chrono has every sensor | no, the Chrono and MQTT backends are unchanged |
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
- **Rough edges**: "only the differential drive robot has an IO interface" still holds; the plant
  interface is written so a quadrotor plant can follow.

### Downstream

- **bitrl** is not affected. Later, an environment around a stack simulation would let an agent
  learn with realistic delays, a reason to keep `StackSimulation` steppable, not only runnable.
- **Python bindings** do not cover the runtime today; the stack simulator, being core-only, is a
  good candidate once it is stable.
- **bitsim_ros2**: the concepts map one to one, node to process, topic to topic, executor to
  executor, depth to QoS depth. A stack file could later be generated from, or turned into, a ROS 2
  launch description.

## Examples

A new section, `15_robot_software_stack`, one effect an example, each building on the last; no
existing example changes. All but the last run without Chrono, in seconds.

| Example | Shows |
| ------- | ----- |
| `first_robot_app` | the `Runner` and a `RobotApp` on the kinematic robot: drive a square from odometry; an observer compares odometry and truth |
| `multi_rate_sensors` | sensor tasks at 200, 50 and 10 Hz feeding an EKF triggered by the IMU; message stamps and data age; what changes if the EKF runs at a fixed rate instead |
| `processes_and_messages` | the same stack in one process, then split in three; the latency of each topic and from sensor to motors, and the tracking error as it grows |
| `cpu_overload` | a slow planner on the controller's core; deadline misses and controller jitter, and the path error they cause; fixed by priorities, then by moving the planner to the other core, then by a single-threaded executor that makes it worse |
| `clock_sync` | two processes whose clocks drift apart; an EKF that fuses mis-stamped data; a synchronisation task that fixes it |
| `navigation_stack` | the full stack: localisation, mapping, planning, control and a mission state machine across several goals; then many configurations compared at once with `parallel_map` |
| `stack_on_the_board` | the navigation stack run for real on the board, and its trace compared with the simulated one |

## Phases

Each phase is a PR, or a few, to bitsim, with its tests; the examples come with the phase that makes
them possible.

1. **A robot without Chrono.** `KinematicDiffDriveRobot` and the missing `SIM_` sensor backends;
   example `first_robot_app` on the existing `Runner`.
2. **The simulator.** Tasks, topics, processes, executors, cores, clocks, the event queue, the
   trace and the report, with the plant interface and the kinematic plant. Tests on schedules worked
   out by hand, such as the classic rate-monotonic task sets whose response times are known.
   Examples `multi_rate_sensors`, `processes_and_messages`, `cpu_overload`.
3. **Ease of use.** The stack file and the task registry, `AppTask`, chains, the Gantt chart script,
   clock correction. Examples `clock_sync`, `navigation_stack`.
4. **The Chrono plant.**
5. **Real execution** on threads, processes and the board. Example `stack_on_the_board`.

## Decisions to make

- **Name and place.** In `bitsim::runtime`, as proposed, or a namespace of its own,
  `bitsim::stack`, in `src/bitsim/stack`. The proposal keeps one runtime, since the `Runner` becomes a
  special case of it.
- **How far the scheduling model goes in phase 2.** Proposed: fixed-priority preemptive cores, the
  two executors, processes pinned to cores. Left for later: EDF, time slicing, migration between
  cores, jobs in segments.
- **Messages.** Typed topics in C++, as proposed, or values as `std::vector<real_t>`, as sensors
  return today; typed topics are safer and clearer, at the cost of registering message types for the
  stack file.
- **Real execution.** Threads in one process first, separate processes later, or both at once.
