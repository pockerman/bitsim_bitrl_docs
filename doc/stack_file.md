\page bitsim_stack_file_guide Describing a stack in a file

A **stack file** is a JSON file that describes a software stack: its cores, its processes, its topics
and its tasks. _bitsim_ reads it and simulates it, or runs it for real, so you can move a task to
another core or change its period without compiling.

This guide gives a template, says what every field means, and then builds the stack of a mobile robot
step by step. For the concepts behind the fields, see
\ref bitsim_software_stack_guide "the guide to simulating a robot's software stack".

The template and the robot's stack come with the example \ref bitsim_example_hello_world_stack_file "hello_world_stack_file", in
`examples/15_robot_software_stack`, as `stack_template.json` and `robot_stack.json`.

## The smallest stack file

Three lists are required, `cores`, `processes` and `tasks`:

```json
{
  "cores": ["core0"],
  "processes": [
    {"name": "my_process", "core": "core0"}
  ],
  "tasks": [
    {"name": "my_task", "process": "my_process", "period": 0.1, "execution": {"constant": 0.002}}
  ]
}
```

The entries refer to each other by name: a task names its process, and a process its core. All times
are in seconds.

## The template

This file has every field but `plant_step`, which needs a simulated robot. Optional fields that are
the same as their default can be deleted.

```json
{
  "ideal": false,
  "transport": {"type": "mqtt"},
  "cores": [
    {
      "name": "core0",
      "cpu": 0,
      "round_robin_slice": 0.1,
      "normal_latency": 0.006,
      "normal_min_granularity": 0.00075,
      "normal_wakeup_granularity": 0.001
    }
  ],
  "processes": [
    {
      "name": "real_time_process",
      "core": "core0",
      "executor": "THREAD_PER_TASK",
      "policy": "FIFO",
      "priority": 50,
      "clock": {"offset": 0.0, "drift_ppm": 0.0, "jitter": 0.0}
    },
    {
      "name": "normal_process",
      "core": "core0",
      "executor": "SINGLE_THREADED",
      "policy": "NORMAL",
      "nice": 0,
      "clock": {"offset": 0.0, "drift_ppm": 0.0, "jitter": 0.0}
    }
  ],
  "topics": [
    {
      "name": "/input",
      "depth": 10,
      "latency": {"same_process": 0.0, "same_core": 0.0, "other_core": 0.0},
      "loss": 0.0
    },
    {
      "name": "/output",
      "depth": 10,
      "latency": {"same_process": 0.0, "same_core": 0.0, "other_core": 0.0},
      "loss": 0.0
    }
  ],
  "tasks": [
    {
      "name": "periodic_task",
      "process": "real_time_process",
      "type": "relay",
      "publishes": "/input",
      "period": 0.1,
      "offset": 0.0,
      "deadline": 0.1,
      "priority": 60,
      "execution": {"constant": 0.001}
    },
    {
      "name": "triggered_task",
      "process": "real_time_process",
      "type": "relay",
      "subscribes": "/input",
      "publishes": "/output",
      "triggers": ["/input"],
      "deadline": 0.05,
      "priority": 50,
      "execution": {"uniform": [0.001, 0.002]}
    },
    {
      "name": "last_task",
      "process": "normal_process",
      "type": "relay",
      "subscribes": "/output",
      "triggers": ["/output"],
      "execution": {"constant": 0.001}
    },
    {
      "name": "task_without_code",
      "process": "normal_process",
      "period": 0.5,
      "execution": {"normal": {"mean": 0.02, "std_dev": 0.005, "min": 0.01, "max": 0.03}}
    }
  ],
  "chains": [
    {"name": "input_to_output", "topics": ["/input", "/output"]}
  ]
}
```

The type `relay` is not part of _bitsim_: the example registers it, as shown
in "The code of the tasks" below. Replace it with your own.

## The fields

A field that an entry does not take is an error, so a misspelt one is found when the file is read.

### The stack

| Field | Required | What it is |
| ----- | -------- | ---------- |
| `cores` | yes | the cores of the robot's computers |
| `processes` | yes | the processes, each on a core |
| `tasks` | yes | the tasks, each in a process |
| `topics` | no | the settings of the topics. A topic that is not listed has the defaults |
| `chains` | no | the paths of topics to measure |
| `plant_step` | with a plant | the step of the simulated robot [s]. Required when the `StackContext` has a plant, an error when it has none |
| `ideal` | no, `false` | `true` for a perfect computer: no execution times, latencies, losses or clock errors |
| `transport` | no, `{"type": "mqtt"}` | how the processes reach each other when a `StackLauncher` runs them for real; the other type is `unix_socket`. A simulation does not use it |

### A core

A core is its name alone, `"core0"`, or an object:

| Field | Default | What it is |
| ----- | ------- | ---------- |
| `name` | required | |
| `round_robin_slice` | 0.1 | the time slice of the `ROUND_ROBIN` threads [s] |
| `normal_latency` | 0.006 | the period in which every ready `NORMAL` thread runs once [s] |
| `normal_min_granularity` | 0.00075 | the shortest slice of a `NORMAL` thread [s] |
| `normal_wakeup_granularity` | 0.001 | how far behind a waking `NORMAL` thread must be to preempt the running one [s] |
| `cpu` | none | the CPU of your computer that the core stands for, from 0. Only for a real run that applies the scheduling |

The name is usually enough.

### A process

| Field | Default | What it is |
| ----- | ------- | ---------- |
| `name` | required | |
| `core` | required | the name of its core |
| `executor` | `THREAD_PER_TASK` | or `SINGLE_THREADED`, one job at a time |
| `policy` | `NORMAL` | or the real-time `FIFO` and `ROUND_ROBIN` |
| `priority` | 1 | from 1 to 99, the highest first; for `FIFO` and `ROUND_ROBIN` |
| `nice` | 0 | from -20 to 19, the lower the larger the share; for `NORMAL` |
| `clock` | a perfect clock | an object with `offset` [s], `drift_ppm` and `jitter` [s], each 0 by default |

### A topic

| Field | Default | What it is |
| ----- | ------- | ---------- |
| `name` | required | |
| `depth` | 10 | the messages each subscriber queues, at least 1 |
| `latency` | no latency | an object with `same_process`, `same_core` and `other_core` [s], each 0 by default. Where the two tasks are decides which one applies |
| `loss` | 0 | the probability that a message is lost, from 0 to less than 1 |

### A task

| Field | Default | What it is |
| ----- | ------- | ---------- |
| `name` | required | |
| `process` | required | the name of its process |
| `period` | | the time between two releases [s] |
| `triggers` | | a list of topics: each message on one of them releases a job |
| `offset` | 0 | when the first job of a periodic task is released [s] |
| `deadline` | the period; none for a triggered task | the time a job has to finish, from its release [s] |
| `priority` | the process's | the priority of the task's own thread, from 1 to 99. Only in a `THREAD_PER_TASK` process with a real-time policy |
| `execution` | no time | how long a job needs the core, see below |
| `type` | none | the name of the task's code. Without it the task only takes time |

A task needs **either** a `period` **or** `triggers`, not both. A task with a `type` also has the
fields of that type, such as `subscribes` and `publishes` of `relay`.

The execution time is one of:

| `execution` | A job takes |
| ----------- | ----------- |
| `{"constant": 0.002}` | always 2 ms |
| `{"uniform": [0.001, 0.003]}` | anything from 1 to 3 ms |
| `{"normal": {"mean": 0.03, "std_dev": 0.005, "min": 0.02, "max": 0.05}}` | about 30 ms, within the limits |
| `{"samples": [0.08, 0.09, 0.12]}` | the times of the list, for example measured ones |

### A chain

| Field | Required | What it is |
| ----- | -------- | ---------- |
| `name` | yes | |
| `topics` | yes | at least two topics, in the order the data goes through them. For each two in a row, a task must read the first and publish the second |

## The code of the tasks

A file cannot hold a task's code, so it names it with `type`. _bitsim_ has these types:

| `type` | Its fields | What it does |
| ------ | ---------- | ------------ |
| `sensor` | `sensor`, `publishes` | reads a sensor of the robot |
| `diff_drive_odometry` | `publishes` | the odometry from the wheel encoders |
| `diff_drive_command` | `subscribes` | applies the velocity commands to the motors |
| `clock_sync_request`, `clock_sync_server`, `clock_sync_client` | `request`, `response`, `client`, `correct_rate` | synchronise a clock |
| `diff_drive_app_sensors`, `diff_drive_app_step` | `app`, `subscribes`, `odometry`, `command` | run an application |

For code of your own, write a class that derives from `TaskBase`, and register it before you read the
file:

```cpp
// Builds the task from its entry in the file
std::shared_ptr<TaskBase> build_relay(const TaskRegistry::json &task, const StackContext &)
{
    return std::make_shared<RelayTask>(utils::io::get_optional<std::string>(task, "subscribes"),
                                       utils::io::get_optional<std::string>(task, "publishes"));
}

// The type's name, how to build it, and its own fields
TaskRegistry::register_type("relay", {build_relay, {"subscribes", "publishes"}});
```

`subscribes` and `publishes` only tell the code which topics to use. What wakes the task is
`triggers`: a task that subscribes to a topic and has a `period` reads it at its own pace.

Reading and running the file takes two lines:

```cpp
auto sim = StackSimulation::from_file("robot_stack.json", StackContext{}, StackSimulationOptions{42});
std::cout << sim.run(10.0).summary(); // 10 s, with 42 as the seed of the random times and losses
```

The `StackContext` holds what JSON cannot: the robot, the plant that simulates it, and the
applications. It is empty here, since a relay needs none of them.

## An example: the stack of a mobile robot

The robot has an IMU, a lidar and two motors, and a computer with two cores. We write its stack file
in five steps.

### 1. List the tasks

Start with what the software has to do, how often, and how long it takes. If you have not measured the
times, guess them:

| Task | Released | Takes |
| ---- | -------- | ----- |
| `imu_driver` | every 5 ms | 0.2 ms |
| `estimator` | by each IMU reading | 0.5 to 1 ms |
| `controller` | every 20 ms | 1 to 2 ms |
| `motor_driver` | by each command | 0.1 ms |
| `lidar_driver` | every 100 ms | 2 ms |
| `mapper` | by each scan | about 30 ms |
| `planner` | every 500 ms | 80 to 120 ms |
| `battery_monitor` | every 100 ms | 0.5 ms |

### 2. Place them in processes, on cores

Keep the short, urgent tasks away from the long ones: the drivers and the control loop get `core0`,
the mapper and the planner `core1`.

```json
"cores": ["core0", "core1"],
"processes": [
  {"name": "drivers", "core": "core0", "policy": "FIFO", "priority": 90},
  {"name": "control", "core": "core0", "policy": "FIFO", "priority": 60},
  {"name": "perception", "core": "core1"},
  {"name": "navigation", "core": "core1", "executor": "SINGLE_THREADED", "nice": 5,
   "clock": {"offset": 0.002, "drift_ppm": 40.0}}
]
```

- `drivers` and `control` are real time, the drivers first.
- `perception` has the defaults: `NORMAL`, and a thread for each task.
- `navigation` gets a smaller share of `core1` than `perception`, because its `nice` value is higher. It
  runs its two tasks on one thread, and its clock is 2 ms ahead and drifts.

### 3. Connect them with topics

```json
"topics": [
  {"name": "/imu", "depth": 20, "latency": {"same_core": 0.0001, "other_core": 0.0005}},
  {"name": "/pose",
   "latency": {"same_process": 0.00002, "same_core": 0.0001, "other_core": 0.0005}},
  {"name": "/cmd_vel", "latency": {"same_core": 0.0001, "other_core": 0.0005}},
  {"name": "/scan", "latency": {"same_process": 0.0002}, "loss": 0.1}
]
```

Give the latency of every place the subscribers may be in, even if you use only one now: a latency
that is left out is 0, so moving a task to another core would make its messages free. `/scan` loses one
message in ten, to see what the mapper does without them.

### 4. Write the tasks

Now the table of step 1 becomes the list of tasks. Two of them:

```json
{"name": "estimator", "process": "control", "type": "relay", "subscribes": "/imu",
 "publishes": "/pose", "triggers": ["/imu"], "deadline": 0.005, "priority": 70,
 "execution": {"uniform": [0.0005, 0.001]}},
{"name": "controller", "process": "control", "type": "relay", "subscribes": "/pose",
 "publishes": "/cmd_vel", "period": 0.02, "offset": 0.002, "deadline": 0.01,
 "execution": {"uniform": [0.001, 0.002]}}
```

- The estimator has `triggers`, so each IMU reading wakes it. It would have no deadline, so it is given
  one: the IMU's period, to be done before the next reading.
- The controller has a `period`, and reads the newest pose when it runs. Its `offset` of 2 ms lets the
  estimator finish first.
- Both are in `control`, of priority 60. The estimator has a `priority` of its own, 70, and goes first.

### 5. Say what to measure

```json
"chains": [
  {"name": "imu_to_motors", "topics": ["/imu", "/pose", "/cmd_vel"]}
]
```

This follows the data from the IMU to the motors.

### The whole file

```json
{
  "cores": ["core0", "core1"],
  "processes": [
    {"name": "drivers", "core": "core0", "policy": "FIFO", "priority": 90},
    {"name": "control", "core": "core0", "policy": "FIFO", "priority": 60},
    {"name": "perception", "core": "core1"},
    {"name": "navigation", "core": "core1", "executor": "SINGLE_THREADED", "nice": 5,
     "clock": {"offset": 0.002, "drift_ppm": 40.0}}
  ],
  "topics": [
    {"name": "/imu", "depth": 20, "latency": {"same_core": 0.0001, "other_core": 0.0005}},
    {"name": "/pose",
     "latency": {"same_process": 0.00002, "same_core": 0.0001, "other_core": 0.0005}},
    {"name": "/cmd_vel", "latency": {"same_core": 0.0001, "other_core": 0.0005}},
    {"name": "/scan", "latency": {"same_process": 0.0002}, "loss": 0.1}
  ],
  "tasks": [
    {"name": "imu_driver", "process": "drivers", "type": "relay", "publishes": "/imu",
     "period": 0.005, "execution": {"constant": 0.0002}},
    {"name": "motor_driver", "process": "drivers", "type": "relay", "subscribes": "/cmd_vel",
     "triggers": ["/cmd_vel"], "priority": 80, "execution": {"constant": 0.0001}},

    {"name": "estimator", "process": "control", "type": "relay", "subscribes": "/imu",
     "publishes": "/pose", "triggers": ["/imu"], "deadline": 0.005, "priority": 70,
     "execution": {"uniform": [0.0005, 0.001]}},
    {"name": "controller", "process": "control", "type": "relay", "subscribes": "/pose",
     "publishes": "/cmd_vel", "period": 0.02, "offset": 0.002, "deadline": 0.01,
     "execution": {"uniform": [0.001, 0.002]}},

    {"name": "lidar_driver", "process": "perception", "type": "relay", "publishes": "/scan",
     "period": 0.1, "execution": {"constant": 0.002}},
    {"name": "mapper", "process": "perception", "type": "relay", "subscribes": "/scan",
     "triggers": ["/scan"], "deadline": 0.1,
     "execution": {"normal": {"mean": 0.03, "std_dev": 0.005, "min": 0.02, "max": 0.05}}},

    {"name": "planner", "process": "navigation", "period": 0.5,
     "execution": {"samples": [0.08, 0.09, 0.12]}},
    {"name": "battery_monitor", "process": "navigation", "period": 0.1,
     "execution": {"constant": 0.0005}}
  ],
  "chains": [
    {"name": "imu_to_motors", "topics": ["/imu", "/pose", "/cmd_vel"]}
  ]
}
```

### What it gives

```
The run: 10.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
imu_driver           drivers         core0      2001  2000     0                 0.200   0.200   0.200         4.0
motor_driver         drivers         core0       500   500     0                 0.100   0.100   0.100         0.5
estimator            control         core0      2000  2000     0                 0.500   0.755   1.000        15.1
controller           control         core0       500   500     0                 1.001   1.503   1.999         7.5
lidar_driver         perception      core1       101   100     0                 2.000   2.000   2.000         2.0
mapper               perception      core1        92    92     0                20.000  32.722  50.909        27.1
planner              navigation      core1        20    19     0                92.000 151.275 185.839        18.2
battery_monitor      navigation      core1       100    99    18                 0.500  39.682 186.339         0.5

core       load [%]  context switches
core0          27.1              5001
core1          47.8               734

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/imu                       2000       2000     0        0                0.100            0.300   0.300
/pose                      2000       2000     0        0                0.020            2.000   2.000
/cmd_vel                    500        500     0        0                0.100            3.603   4.099
/scan                       100         92     8        0                0.200            2.200   2.200

chain                readings  ends   latency [ms]: mean     p95     max   age [ms]: mean     p95     max
imu_to_motors             2000   500              11.099  18.894  19.099            3.603   4.053   4.099
```

- **The control loop is on time.** No task of `core0` is late, and the motors act on data that is
  4.1 ms old at most.
- **`battery_monitor` is late 18 times**, although it takes 0.5 ms and `core1` is half idle. It shares
  the one thread of `navigation` with the planner, and waits for the whole of its job. Delete
  `"executor": "SINGLE_THREADED"` and run again: it is never late, and responds in 5 ms at most.
- **The mapper runs 92 times for 100 scans.** The other 8 were lost, and nothing wakes it for those.

This is what a stack file is for: the problem and its solution were both found by editing one line,
before any of the code was written.

## When something is wrong

A mistake stops the program with a message that names the entry:

| Mistake | Message |
| ------- | ------- |
| `"perido"` for `"period"` | `stack file: task controller takes no key "perido"; it takes name, process, ...` |
| a core that is not listed | `Stack: process control is on core core2, which the stack does not have` |
| a `period` and `triggers`, or neither | `Stack: task mapper needs either a positive period or triggers` |
| a type that is not registered | `TaskRegistry: no task type maper` |
| a `priority` on a task of a `NORMAL` or `SINGLE_THREADED` process | `Stack: task mapper has a priority of its own, which only a THREAD_PER_TASK process of a real-time policy gives` |
| `"fifo"` for `"FIFO"` | `stack file: no scheduling policy fifo; FIFO, NORMAL, ROUND_ROBIN` |
| a chain with a step missing | `Stack: chain imu_to_motors has no task that reads /imu and publishes /cmd_vel` |

**One mistake is not found: the name of a topic.** A topic does not have to be listed, so `"/scn"` in
`triggers` is taken for another topic, on which no message ever comes. The task never runs. If the
report shows a task with 0 jobs, check its `triggers` first.
