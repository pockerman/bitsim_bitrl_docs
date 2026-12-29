\page bitsim_software_stack_guide Simulating a robot's software stack

**Status: the stack simulator is built** (bitsim 22.1.1): tasks, processes, executors, the Linux
policies, cores, typed topics, clocks and their correction, the Chrono robot, the stack in a file,
chains, a Gantt chart of the trace, and a `RobotApp` run as tasks, with the examples of the section
`15_robot_software_stack`. The same tasks also run for real, on threads or in processes of their own.
Still to come, in phase 4 of \ref bitsim_software_stack_design "the design note": the board.

A robot's behaviour depends on its algorithms, and on the computer that runs them: when each piece
of code runs, how long it takes, how long its data took to arrive, and which clock stamped it. This
guide explains what a robot's software stack is, why its timing matters, how to reason about it,
and how bitsim simulates it, so that you can try a stack's design, find its timing problems and tune
it before it runs on a board.

## What a software stack is

A robot's software is not one loop. It is layers of programs, each with its own pace:

| Layer | Does | Typical rate |
| ----- | ---- | ------------ |
| Drivers | read the sensors, command the motors | as fast as the device: an IMU at 100 to 1000 Hz, wheel encoders at 50 Hz, a lidar at 10 Hz, a camera at 30 Hz |
| Estimation | fuses the readings into where the robot is: odometry, an EKF, localisation against a map | with its fastest input |
| Mapping and perception | builds a map, finds obstacles, lines or landmarks | with the lidar or the camera |
| Planning | finds a path to the goal | 1 Hz or on demand; slow, and slow to compute |
| Control | follows the path: pure pursuit, PID, MPC | 20 to 100 Hz; must be on time |
| Mission | decides what to do next: the next goal, stop, recharge | on events |

These programs run as **processes**, as the nodes of a ROS 2 system do, each with **threads**
inside it. They share the computer's **cores**, and talk by publishing **messages** on **topics**:
the IMU driver publishes on `/imu`, the estimator subscribes to it and publishes the pose on `/pose`,
the controller subscribes to the pose and the path and publishes velocity commands on `/cmd_vel`,
which the motor driver applies.

## Why timing matters

On an ideal computer every piece of code takes no time, every message arrives at once and every
clock agrees. On a real one:

- **Computing takes time, and code waits for the core.** A controller ready at 10 ms runs when the
  core is free; if the planner holds it, the command is late.
- **Data is old when it is used.** A pose computed from an IMU sample 30 ms old is the pose of 30 ms
  ago. A robot at 0.5 m/s has moved 1.5 cm since; turning at 1 rad/s, 0.03 rad.
- **Delay costs stability.** A delay \f$\tau\f$ in a loop adds a phase lag of \f$\omega\tau\f$ at
  the frequency \f$\omega\f$. Gains tuned on the ideal computer can make a real robot oscillate.
- **Jitter** (the variation of the delay) makes a controller that assumes a fixed period wrong
  by a varying amount.
- **Messages are dropped** when a queue is full or a link loses them.
- **Clocks disagree.** Each process reads its own clock; clocks start at different offsets and
  drift, a typical crystal by tens of parts per million: 40 ppm is 40 µs every second, 0.14 s an
  hour. An estimator fusing two sensors stamped by different clocks fuses them at the wrong times.

None of this appears on the ideal computer, and all of it changes how the robot behaves.

## The concepts

### Tasks, jobs and response times

A **task** is a piece of code that runs again and again: a driver, the estimator, the controller.
Each time it runs is a **job**. A job is **released**, periodically or when a message arrives; it
**starts** when the core gives it time, may be **preempted** by more urgent work, and **finishes**
after its **execution time** \f$C\f$ has been served. Its **response time** \f$R\f$ is from release
to finish. A task may have a **deadline** \f$D\f$, often its period \f$T\f$: a job not finished
by then has **missed** it.

The **utilisation** of a core is \f$U = \sum_i C_i / T_i\f$, the fraction of the core its tasks
need. Above 1 the core cannot keep up, whatever the scheduler.

### Processes, threads and executors

A **process** is a program, with its memory and its clock; a crash, a restart or a priority belongs to
a process. Its **threads** are what a core runs. How a process's tasks share its threads is its
**executor**:

- a **single-threaded executor**, the default of ROS 2, runs one callback at a time, in order: a long
  callback delays every other one of the process;
- a **thread per task** lets each task be scheduled on its own, with its own priority, as a
  real-time controller is written;
- a **multi-threaded executor** runs callbacks on a pool of threads.

### Scheduling policies

When several threads are ready on one core, the operating system's **scheduler** picks one. Linux,
the system of most robot computers, offers these policies:

| Policy | How it chooses | Typical use |
| ------ | -------------- | ----------- |
| `SCHED_FIFO` | the highest priority (1 to 99) runs until it finishes or blocks; a higher one preempts it | control loops and drivers: real time |
| `SCHED_RR` | as `SCHED_FIFO`, but threads of equal priority take turns in time slices | real-time threads of equal importance |
| `SCHED_OTHER` (normal) | a fair share of the core, weighted by the `nice` value (-20 to 19): the thread that has had least of its share runs next, for a slice | everything else: what a process gets by default |
| `SCHED_DEADLINE` | the earliest deadline first, each thread with a runtime budget per period | hard real time with known execution times |

Real-time policies come before normal ones: a ready `SCHED_FIFO` thread always runs before a normal
thread. So a real-time thread that never blocks starves the rest of the system, and a controller left
at the normal policy shares the core fairly with a planner that may hold it for a whole slice.

### Analysing a schedule by hand

For tasks of fixed priority on one core, two classic results tell whether every deadline is met.
With **rate-monotonic** priorities, the shorter the period the higher the priority, \f$n\f$ tasks
with deadlines equal to their periods always meet them if

\f[
U \le n\left(2^{1/n} - 1\right),
\f]

0.83 for two tasks, 0.78 for three, tending to \f$\ln 2 \approx 0.69\f$. Above the bound they may
still meet them; **response-time analysis** decides exactly. The worst response time of task \f$i\f$
is the smallest solution of

\f[
R_i = C_i + \sum_{j \in hp(i)} \left\lceil \frac{R_i}{T_j} \right\rceil C_j,
\f]

where \f$hp(i)\f$ are the tasks of higher priority, found by iterating from \f$R_i = C_i\f$.

Take an IMU driver (\f$T = 5\f$ ms, \f$C = 0.5\f$ ms), a controller (\f$T = 10\f$ ms,
\f$C = 2\f$ ms) and a planner (\f$T = 100\f$ ms, \f$C = 30\f$ ms) on one core. \f$U = 0.6\f$, under
the bound of 0.78, so every deadline is met. The controller's worst response is 2.5 ms; the
planner's, iterating 30, 39, 42, 44.5, 44.5, is 44.5 ms.

These results assume what a real stack rarely is: independent tasks, known worst execution times,
no messages, one core. Simulation takes over where they stop, and the hand results are how the
simulator is tested.

### Topics, latency and data age

A message takes time from its publisher to its subscriber: a copy within a process, a context switch
between processes on one core, an inter-process or network transfer otherwise. A topic has a
**queue depth**: when it is full the oldest message is dropped. A subscriber that needs every
sample, an estimator integrating an IMU, takes them all; one that needs only the newest, a
controller reading the pose, takes the latest.

Data flows through **chains** of tasks, from a sensor to the motors. Two measures matter:

- the **end-to-end latency** (or reaction time): from a sensor reading to the first motor command
  that used it;
- the **data age**: how old the sensor data behind a command is when the command is applied.

They are not the response times of the tasks added up: a task in the chain reads its input only when
it is released, so the periods of the chain's tasks add waiting that no single response time shows.

### Clocks and their synchronisation

A message carries a **stamp**, the time its data was produced, read on the clock of the process that
produced it. A process's clock reads \f$c(t) = c_0 + (1 + \rho)\,t\f$, with an offset \f$c_0\f$ and
a drift \f$\rho\f$. To fuse data from several processes or computers, their clocks are
**synchronised**: NTP or PTP exchange stamped messages, estimate each clock's offset from the
round trip, and correct it. The correction is as good as the exchange's delay is symmetric.

## How bitsim simulates a stack

bitsim simulates the computer as well as the robot, with a **discrete-event simulator** of the
software, in `bitsim::runtime`:

- Simulated time moves from event to event: a release, the end of a job, a message delivered, a
  slice ended. Nothing runs in parallel, so a run is **deterministic** (the same stack and seed give
  the same run) and **cheap**: simulating the software costs little next to stepping the robot.
- A task's code runs instantly on your computer; its **execution time is modelled**, a constant, a
  distribution, or samples measured on a board. A job reads its inputs when it starts and publishes
  its outputs when its execution time has been served.
- **Processes** are pinned to **cores**, run their tasks with an **executor**, and their threads are
  scheduled by the Linux **policies** above.
- **Topics** are typed, with latencies by where publisher and subscriber are, queue depths and losses.
- Each process has its own **clock**, with offset, drift and jitter, which a task can correct, as
  a synchronisation task does.
- The robot's body, the **plant**, is the Chrono robot: its dynamics, contacts and world come from
  Chrono's 3D multibody engine, advanced in fixed steps. Sensor tasks read it through the simulated sensors; command topics drive
  it. The stack reaches the robot only through topics, so it does not know which plant it runs on.

It is the approach of TrueTime, the MATLAB toolbox for control loops on real-time kernels and
networks, with the vocabulary of ROS 2.

## The workflow

1. **Get the algorithm right on the ideal computer**: a `RobotApp` on the `Runner`, as
   `first_robot_app` does, or the stack with no timings: every timing model defaults to ideal, no
   execution time, no latency, no loss and a perfect clock. A stack file's `"ideal": true` turns
   them all off at once, so the ideal and the realistic run differ by one line.
2. **Put it on the stack**: the same tasks, with execution times, processes, cores, latencies and
   clocks. Compare with the ideal run: the difference is what timing costs.
3. **Tune and calibrate there**: priorities and policies, rates, which process a task is in and which
   core a process is on, and gains that cope with the delay.
4. **Run it on the board**, and compare its trace with the simulated one; feed the execution times
   measured there back into the simulation.

## Describing a stack

A task is a class with a `setup()`, where it subscribes and advertises, and a `run()`, one job:

```cpp
class ControllerTask final : public bitsim::runtime::TaskBase
{
  public:
    void setup(TaskContextBase &context) override
    {
        pose_ = context.subscribe<Pose>("/pose");
        command_ = context.advertise<DiffDriveVelocityCmd>("/cmd_vel");
    }

    void run(TaskContextBase &context) override
    {
        if (const auto pose = context.latest(pose_)) // the newest pose, if one came
            context.publish(command_, follower_.command(pose->value()));
    }

  private:
    Subscription<Pose> pose_;
    Publisher<DiffDriveVelocityCmd> command_;
    PathFollower follower_; // a path follower of your own
};
```

`take()` gives every message queued since the last job, `latest()` the newest. A message carries
its value, `value()`, its `stamp`, the publisher's clock when its data was produced, and its `origin`,
the true time of the sensor reading behind it. What a job publishes leaves when the job finishes.

The library has the tasks every differential drive robot needs: `SensorTask`, a sensor's driver,
`DiffDriveOdometryTask`, the wheel encoders, and `DiffDriveCommandTask`, the motor driver, which
applies the newest `control::cmds::DiffDriveVelocityCmd`.

The stack is then built in C++: cores, topics, the plant, processes and tasks, each with its
configuration.

```cpp
StackSimulation sim({.seed = 42});
sim.add_cores({"core0"})
    .add_topic({"/pose", 10, 0.00002, 0.0001, 0.0005}) // depth, then latencies [s]
    .add_topic({"/cmd_vel", 10, 0.00002, 0.0001, 0.0005})
    .set_plant(std::make_shared<CHRONO_DiffDrivePlant>(system, robot), 0.005)
    .add_process(control)                               // a ProcessConfig
    .add_task(controller_config, std::make_shared<ControllerTask>())
    .add_task(motor_config, std::make_shared<DiffDriveCommandTask>(robot, "/cmd_vel"));
// ... the drivers and the estimator

while (!done() && sim.now() < 60.0)
    sim.run_until(sim.now() + 0.1);
const auto report = sim.report();
report.write_trace("trace.csv");
std::cout << report.summary();
```

A `ProcessConfig` gives the core, the executor, the policy with its priority or `nice` value, and
the clock. A `TaskConfig` gives the process, the period or the triggering topics, the deadline, the
priority and the execution time, which `ExecutionTimeBase::create()` builds from JSON:
`{"constant": 0.002}`, `{"uniform": [0.001, 0.003]}`,
`{"normal": {"mean": 0.08, "std_dev": 0.02, "min": 0.04, "max": 0.2}}` or `{"samples": [...]}`. A
task with no code only takes time on its core, as a mapper or a vision task you have not written
yet. The examples of the section read all of it from a JSON file of their own.

### The stack in a file

The stack can also be a JSON file, next to the robot file: cores, processes, topics, tasks and
chains. The examples from `end_to_end_latency` on read theirs this way.

```json
{
  "ideal": false,
  "cores": ["core0", "core1"],
  "plant_step": 0.005,
  "processes": [
    {"name": "drivers", "core": "core0", "executor": "THREAD_PER_TASK", "policy": "FIFO",
     "priority": 90},
    {"name": "control", "core": "core0", "executor": "SINGLE_THREADED", "policy": "FIFO",
     "priority": 80, "clock": {"offset": 0.002, "drift_ppm": 40.0}},
    {"name": "navigation", "core": "core1", "executor": "THREAD_PER_TASK", "policy": "NORMAL"}
  ],
  "topics": [
    {"name": "/imu", "depth": 20,
     "latency": {"same_process": 0.00002, "same_core": 0.0001, "other_core": 0.0005}}
  ],
  "tasks": [
    {"name": "imu_driver", "process": "drivers", "type": "sensor", "sensor": "IMU",
     "publishes": "/imu", "period": 0.005, "priority": 90, "execution": {"constant": 0.0005}},
    {"name": "controller", "process": "control", "type": "controller", "period": 0.01,
     "execution": {"uniform": [0.001, 0.002]}},
    {"name": "planner", "process": "navigation", "period": 1.0,
     "execution": {"normal": {"mean": 0.08, "std_dev": 0.02, "min": 0.04, "max": 0.2}}}
  ],
  "chains": [ {"name": "imu_to_motors", "topics": ["/imu", "/pose", "/cmd_vel"]} ]
}
```

A task's `"type"` names its code, built by the `TaskRegistry`; a task with no type, the planner
here, only takes time on its core. The library's types are `sensor`, `diff_drive_odometry`,
`diff_drive_command`, the clock synchronisation tasks and the tasks of an application (below); you
add your own, `"controller"` here, with `TaskRegistry::register_type()`, giving the keys it takes.
A key an entry does not take is an error that names the entry, so a misspelt `"perido"` stops the
run instead of being ignored. What JSON cannot describe comes in a `StackContext`:

```cpp
StackContext context;
context.robot = robot;                                               // its sensors and motors
context.plant = std::make_shared<CHRONO_DiffDrivePlant>(system, robot);

auto sim = StackSimulation::from_file("stack.json", context, {.seed = 42});
const auto report = sim.run(60.0);
const auto controller = sim.task<ControllerTask>("controller");    // ask it whether it is done
```

### An application on the stack

A `DiffDriveApp` written for the `Runner` runs on the stack unchanged, through
`DiffDriveAppTasks`, which makes its tasks:

- **sensor tasks**, woken by the topics of the sensors they serve: for each reading that arrived,
  in order, they call the app's `on_sensors()` with the reading's stamp. Give a slow sensor, a lidar,
  a task of its own, so that a scan costs what a scan costs and an IMU sample what a sample costs.
- **the step task**, periodic with the app's control period: it calls `step()`, where
  `odometry()` is the newest pose that arrived and `set_velocity()` publishes the command.

```cpp
context.apps["navigation"] = std::make_shared<DiffDriveAppTasks>(app, robot);
```

```json
{"name": "app_step", "process": "app", "type": "diff_drive_app_step", "app": "navigation",
 "odometry": "/odom", "command": "/cmd_vel", "period": 0.05, "execution": {"constant": 0.002}},
{"name": "app_scan", "process": "app", "type": "diff_drive_app_sensors", "app": "navigation",
 "subscribes": ["/scan"], "triggers": ["/scan"], "execution": {"constant": 0.012}}
```

The app's sensors are the robot's: its sensor tasks put the values that arrived back in them before
calling `on_sensors()`. So a `step()` that reads a sensor directly sees the driver's newest read, not
what reached the app.

### Correcting clocks

A task can correct its process's clock, `context.correct_clock({step, rate_ppm})`, which takes effect
when its job finishes; the process's periodic tasks then follow the corrected clock. The library has
the three tasks of NTP over topics: `clock_sync_request`, periodic, `clock_sync_server`, which
answers, and `clock_sync_client`, which steps the clock by the offset it measures and, with
`"correct_rate": true`, corrects its drift too. As on a real network, the correction is as good as
the two ways take as long: what the request takes longer than the answer, half of it stays on the
clock.

### Running it for real

A `StackRunner` runs the same stack file and the same tasks on threads of your computer, in real time,
and gives the same report:

```cpp
auto runner = StackRunner::from_file("stack.json", StackContext{}, StackRunnerOptions{});
const auto report = runner->run(5.0);
report.task("planner").execution_times; // the CPU time of every job [s]
```

Use it to replace guessed execution times by measured ones: `{"samples": [...]}` as a task's
`"execution"` replays them in the simulation, where periods, threads and priorities are quick to try.
\ref bitsim_example_simulated_and_real does this. Measure on the computer the stack will run on: a
laptop's times are not a board's.

The tasks run at the same time as each other, so what they share other than topics needs a lock. The
latencies, losses and clock errors of the file are the simulation's only. Its cores, policies and
priorities are applied with `StackRunnerOptions::apply_scheduling`, which needs a `"cpu"` for each core
and, for the real-time policies, the rights; without it the operating system places the threads.

To run each process of the file as a process, so that a crash ends one and messages really travel, use
a `StackLauncher`:

```cpp
MessageRegistry::register_type<Goal>("goal"); // the application's own types that cross processes
const auto launcher = StackLauncher::from_file(
    "stack.json", [](const std::string &process) { return make_context(process); });
const auto report = launcher.run(5.0);
report.topic("/imu").latency_percentile(0.5); // measured, from one process to the other [s]
```

The function makes the robot in the process that uses it. The report is one, chains across processes
included; if a process crashes, the others are stopped and `run()` throws, saying which. The program
must not have started other threads when it launches the stack. A simulation can: with OpenMP, as in a
build with Chrono, matrix products leave threads behind. So launch first, and simulate after.

The messages go over the `"transport"` of the stack file: `{"type": "mqtt"}`, the default, which needs a
broker, or `{"type": "unix_socket"}`. With Mosquitto, put `set_tcp_nodelay true` in its configuration:
without it, messages every 5 ms took 11 ms instead of 0.5 in \ref bitsim_example_stack_in_processes.

## Reading the results

A run's `StackReport` has

- **the trace**: every release, start, preemption, resumption, finish, missed deadline, message,
  drop and loss, with its time, task, job, process, core and topic; `write_trace()` writes it to a
  CSV file;
- **per task**: the jobs released and finished, the deadlines missed, response times (minimum,
  mean, maximum, percentiles), the delay from release to start, the time on the core, and the age
  of the data behind each input;
- **per topic**: messages published, delivered, dropped and lost, latency and data age;
- **per core**: load and context switches;
- **per chain**, a path of topics from a sensor to the motors given in the stack file's `"chains"`
  or by `add_chain()`: the **end-to-end latency** of each reading, from it to the first command that
  acted on it or on a newer one, and the **data age** of each end, mean, maximum and percentiles;
- **per process**, when a clock was corrected: the corrections, the drift and the clock's error at
  the end.
- `chart(tasks, from, to, step)`, a text Gantt chart of an interval, a row per task, and
  `summary()`, a table of all of the above.

The robot's state comes from the robot itself, the Chrono robot, which the caller reads between
two `run_until()`.

`bitsim.stack_trace`, in the Python package, draws a trace as a Gantt chart, a lane per task, running
in its core's colour, waiting in grey, missed deadlines in red:

```
python -m bitsim.stack_trace trace.csv --output gantt.png --from 0 --to 0.1
```

It is plain Python, with matplotlib only to draw, so it needs no bindings.

Read the robot's behaviour and the stack's timing together: a jump in the tracking error that lines
up with the planner's jobs in the chart is a scheduling problem, not a control one. Read a run's end
pose as one sample: Chrono can move it by centimetres between two builds of the same program
(bitsim #418), while the stack's numbers do not change.

## Good practice the simulator lets you check

- Give the control loop and its drivers a real-time policy, and keep long, slow work, planning and
  mapping, at the normal policy or on another core.
- Never let a real-time thread spin: it starves everything below it.
- Stamp data when it is acquired, by the driver, not when it is used.
- Take the latest message where only the newest matters, every message where each one does.
- Synchronise the clocks of processes on different computers before fusing their data, and
  correct their rate as well as their offset, or they drift apart again between two corrections.
- Release a task just after the data it needs arrives, or wake it by that data: most of a chain's
  latency is waiting for the next job, not computing.
- Tune gains on the stack, not on the ideal computer: they must cope with the real delay.

## Examples

The section `15_robot_software_stack` shows one effect an example:

1. `first_robot_app`: a robot application on the ideal computer, the `Runner`, driving a square
   from odometry on the Chrono robot.
2. `task_scheduling`: tasks on one core under `FIFO` and `ROUND_ROBIN`, with the response times
   worked out above.
3. `processes_and_policies`: processes, executors and the fair `NORMAL` policy.
4. `messages_and_clocks`: topics with latency and depth, triggered tasks, drifting clocks.
5. `multi_rate_sensors`: sensors at 200, 50 and 10 Hz on the Chrono robot; stamps and data age.
6. `processes_and_messages`: the stack that drives the square, in one process, then in three, on one
   core and on two.
7. `cpu_overload`: a mapper sharing the stack's core; which deadlines go first, and what the robot
   feels.
8. `end_to_end_latency`: chains, from stack files: the same controller every 20 ms, every 20 ms just
   after the IMU, and woken by every pose; their latency, data age and Gantt charts.
9. `clock_sync`: a camera process whose clock is behind and slow, a fusion task that pairs images
   with the wrong IMU readings, and NTP over topics that fixes it, unless the path is asymmetric.
10. `navigation_stack`: a navigation app, localisation, mapping, planning, control and a mission,
    across a warehouse to four goals, on four stack files compared at once with `parallel_map`.

11. `simulated_and_real`: a stack simulated with guessed execution times, run for real on threads, and
    simulated again with the times measured.
12. `stack_in_processes`: the same stack with its processes real, over Unix sockets and MQTT, its
    latencies given back to the simulation, and a process that crashes.

Coming with the rest of phase 4: the same stack on a board.
