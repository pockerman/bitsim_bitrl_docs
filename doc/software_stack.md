\page bitsim_software_stack_guide Simulating a robot's software stack

In this guide we discuss how _bitsim_ enables software stack simulation. The behaviour of a robotic system depends both
on the algorithms implemented and the hardware these algorithms run on. In a simulated environment algorithms may perform excellently.
However, once they are deployed on the actual board their performance may be degraded.

This guide explains what a robot's software stack is, why its timing matters, how to reason about it,
and how to use _bitsim_  in order to simulate it. The main components that allow us to simulate a software stack within _bitsim_ are:

- Tasks
- Jobs
- Response times
- Processes
- Threads
- Executors
- Scheduling policies

This guide discusses all these and presents examples on how to create and combine them into a working simulation.


## What a software stack is

A robot's software is not one loop. It is layers of programs each with its own pace and purpose.
The table below shows some of the core software components that it may be running on a robotic platform.

| Component | Does | Typical rate |
| ----- | ---- | ------------ |
| Drivers | read the sensors, command the motors | as fast as the device: an IMU at 100 to 1000 Hz, wheel encoders at 50 Hz, a lidar at 10 Hz, a camera at 30 Hz |
| Estimation | fuses the readings into where the robot is: odometry, an EKF, localisation against a map | with its fastest input |
| Mapping and perception | builds a map, finds obstacles, lines or landmarks | with the lidar or the camera |
| Planning | finds a path to the goal | 1 Hz or on demand; slow, and slow to compute |
| Control | follows the path: pure pursuit, PID, MPC | 20 to 100 Hz; must be on time |
| Mission | decides what to do next: the next goal, stop, recharge | on events |

All these components need to take their time share on the hardware CPU(s). We may execute these as separate processes (aka nodes of a ROS 2 system).
Each process then executes at least one thread. The picture below shows the layers of a robot's software stack and what _bitsim_ has of each. The layers
follow the generic robot software stack from [1].

 \image html software_stack_layers.svg "The layers of a robot's software stack" width=100%

For a robot to successfully execute its task these processes must execute their task accurately and on time.
In addition, these processes must be able to communicate as the output of one process is the input for another. For example the process that executes the 
estimation module needs the input from the sensors and actuators whilst planning needs the estimation output, the mapping (or localisation) output and the mission.
Thus there is a need for the involved processes to communicate with each other.

### Inter-process communication

There are various ways a process can communicate with another one e.g. sockets, over a broker or even maybe a shared file.
_bitsim_ supports two process communication mechanisms: MQTT and Unix sockets. They both implement the `bitsim::distributed::Transport` interface.
Regardless of which approach you use a message can be lost. For example, MQTT may be sending messages with zero QoS.  


### Why timing matters

On an ideal computer every piece of code takes no time. Furthermore, every message arrives at once and every
clock agrees. However, on real hardware process communication is extra time that we need to account for in the time budget.
In addition, we need to be aware of issues like:

- Computing takes time. A command is late if its code is slow or has to wait for the core
- Data may be old when it is used
- Delay costs stability. A delay \f$\tau\f$ in a loop adds a phase lag of \f$\omega\tau\f$ at
  the frequency \f$\omega\f$. Gains tuned on the ideal computer can make a real robot oscillate
- Jitter. The delay varies from one job to the next, so a controller that assumes a fixed period is wrong by a varying amount
- Messages can be  dropped (e.g. when a queue is full or a link loses them).
- Clocks disagree. Each process reads its own clock; clocks start at different offsets and
  drift

None of this appears on the ideal computer, and all of it changes how the robot behaves.


### How bitsim simulates a stack

_bitsim_ simulates a software stack with a discrete-event simulator, `bitsim::runtime::StackSimulation`. The simulated time jumps from one event, such as the release of a job or the end of one, to the next. The concepts below are explained in the next sections; in short:

**Time**
- The simulator handles one event at a time even when it simulates several cores. A run is therefore deterministic: the same stack and seed give the same run.
- The code of a task really runs but takes no simulated time. How long it would take on the robot's computer comes from a model: a constant, a distribution, or times measured on a board.
- A job reads its inputs when it starts and its messages are published when it finishes.

**The software**
- Each process is pinned to a core and runs its tasks on threads as its executor says. Each core shares its time between its threads by their scheduling policies.
- Tasks exchange typed messages over topics. A topic has a queue depth, a probability of losing a message, and a latency that depends on whether the two tasks are in the same process, on the same core or on different cores.
- Each process has its own clock, with an offset, drift and jitter, which a task can correct.

**The robot**
- A simulation can include the robot's body and its world advanced in fixed steps. _bitsim_'s plant is a Chrono robot, so the dynamics and contacts come from Chrono's multibody engine. Without a plant, only the software is simulated.

The approach is similar to that of <a href="https://github.com/sfischme/truetime">TrueTime</a>, a MATLAB/Simulink toolbox that simulates control loops together with real-time kernels and networks.

Overall, _bitsim_, enables the following workflow:


1. Get the algorithm right on the ideal computer
2. Put it on the stack: the same tasks, with execution times, processes, cores, latencies and
   clocks. Compare with the ideal run: the difference is what timing costs.
3. Tune and calibrate there: priorities and policies, rates, which process a task is in and which
   core a process is on, and gains that cope with the delay.
4. Run it on the board and compare its trace with the simulated one; feed the execution times
   measured there back into the simulation.

Let's now review the relevant concepts and how these are modelled in _bitsim_.

## The concepts

Let's now discuss the core concepts that _bitsim_ uses for enabling a software stack simulation.
We have already mentioned these but they are repeated below:

- Tasks
- Jobs
- Response times
- Processes
- Threads
- Executors
- Scheduling policies

In the following we go over all these concepts and present examples. Let's start with tasks

### Tasks

Within _bitsim_  a task is a piece of code that runs repeatedly. Examples of tasks are a driver, an estimator or a  controller.
A software stack task derives from `bitsim::runtime::TaskBase`. Below is an example of a task.
The full code is in the example \ref bitsim_example_hello_world_task "hello_world_task".

```cpp
class HelloWorldTask final : public TaskBase
{
  public:
    void run(TaskContextBase &context) override;
};

void HelloWorldTask::run(TaskContextBase &context)
{
    std::cout << "Hello world from job " << context.job() << " at " << context.now() << " s\n";
}
```

A user defined task has to override the `run()` method of the base class. Notice that  the `run()` function above has no loop and no sleep. The simulation calls it whenever a job is due. The task class doesn't know its period, process or core. These are specified during the configuration of the task, so you can change them without touching the task (see below).

### Jobs

As mentioned above, a task is just the code i.e. the instructions we want the CPU to execute. A job is one execution of the task.
So a task may have more than one jobs associated with it. A job gets executed by a `bitsim::runtime::StackSimulation` instance. 
The code below configures the task we defined above and passes it to the `bitsim::runtime::StackSimulation` instance. It does the same for `urgent`,
a second and more urgent task that only needs the core. The next section shows how the processes are made.



```cpp
// A periodic task whose every job needs the core for the execution time [s]
TaskConfig make_task(const std::string &name, const std::string &process, real_t execution)
{
    TaskConfig task;
    task.name = name;
    task.process = process;
    task.period = PERIOD;
    task.execution = std::make_shared<ConstantExecutionTime>(execution);
    return task;
}

// ...

TaskConfig hello = make_task("hello_world", "hello_process", HELLO_EXECUTION);
hello.deadline = deadline;
const TaskConfig urgent = make_task("urgent", "urgent_process", URGENT_EXECUTION);

StackSimulation sim;
sim.add_core({"core0"})
    .add_process(make_process("hello_process", 10))
    .add_process(make_process("urgent_process", 20))
    .add_task(hello, std::make_shared<HelloWorldTask>())
    .add_task(urgent, std::make_shared<UrgentTask>());
sim.run_until(DURATION);
```

A job is released periodically or when a message arrives. It starts when the core gives it time. A job may be preempted by more urgent work. A job may finish
after its execution time \f$C\f$ has been served. In the example above we specify the following


```cpp
constexpr real_t PERIOD = 0.5;             // T [s]
constexpr real_t HELLO_EXECUTION = 0.01;   // C of the hello world task [s]
constexpr real_t URGENT_EXECUTION = 0.004; // C of the urgent task [s]
constexpr real_t DURATION = 1.9;           // four jobs of each task [s]
```

So \f$C\f$  is how long a job needs the core to itself. In a simulation _bitsim_ doesn't measure it you need to specify it in the task's config. To say that a job takes 10 ms:

```cpp
task.execution = std::make_shared<ConstantExecutionTime>(0.01); // C = 10 ms
```

**Response time:** A job's response time \f$R\f$ is from release to finish.

 A task may have a deadline \f$D\f$:  the time each job has to finish. This time is counted from its release. It is often the task's period \f$T\f$, so that each job finishes before the next one is released. A job misses its deadline if its response time is longer: \f$R > D\f$.  The attribute `TaskConfig::deadline` sets \f$D\f$. If you leave it out, a periodic task's deadline is its period, and a triggered task has none. So `HelloWorldTask` above has \f$D = T = 0.5\f$ s.  Note that a miss is recorded, not enforced i.e. the job isn't stopped instead it carries on and finishes late. The miss appears in the trace and is counted in the report as `n_deadline_misses`.

 Executing the code above for different deadlines produces the following:

 ```
Deadline 20 ms
Hello world from job 0 at 0.004 s
Hello world from job 1 at 0.504 s
Hello world from job 2 at 1.004 s
Hello world from job 3 at 1.504 s
R = 14 ms, deadlines missed: 0 of 4
t [ms]               500       510       
urgent (core0)       ####................
hello_world (core0)  ----##########......

Deadline 10 ms
Hello world from job 0 at 0.004 s
Hello world from job 1 at 0.504 s
Hello world from job 2 at 1.004 s
Hello world from job 3 at 1.504 s
R = 14 ms, deadlines missed: 4 of 4
t [ms]               500       510       
urgent (core0)       ####................
hello_world (core0)  ----######!###......

 ```

The utilisation of a core is defined as:

\f[
U = \sum_i C_i / T_i
\f]

This is the fraction of the core its tasks need.
Above 1 the core cannot keep up, whatever the scheduler. In the example above, \f$U = 10/500 + 4/500 = 0.028\f$: the core is idle 97 % of the time. Still, with a deadline of 10 ms every job of `HelloWorldTask` is late because it waits for the urgent task first. A low utilisation doesn't guarantee that deadlines are met.
In _bitsim_, `report.load("core0")` gives the fraction of the run the core was actually busy. For this example that works out slightly higher, at 0.0295: four jobs of each task take \f$4 \times 14 = 56 ms\f$, and the run stops at 1.9 s instead of 2 s. 

### Processes

A  process is a program with its memory and its clock. A process can have a priority. A process can also crash or be restarted.
A thread is what a process executes. The code snippet below shows how to configure a process in _bitsim_:

```cpp
// A real-time process on core0: the higher priority gets the core first
ProcessConfig make_process(const std::string &name, int_t priority)
{
    ProcessConfig process;
    process.name = name;
    process.core = "core0";
    process.policy = SchedulingPolicy::FIFO;
    process.priority = priority;
    return process;
}
```

A process is then attached to the `bitsim::runtime::StackSimulation` instance with `add_process()`, as in the code of the previous section.

### Threads

A job needs a thread to run on. 
A process has at least one thread i.e. the main thread.
In other words, a thread is what a CPU core runs. Threads in a process share the memory allocated to the process. 

### Executors

An executor specifies how a process's tasks share its threads. In other words,  the executor of a process decides which thread runs which job.
Examples of executors are:

- single-threaded executor: Has one thread for all the tasks of the process. It runs one job at a time in the order they were released. So a long job delays all the others. This is the default in ROS 2.
- thread per task: Gives each task a thread of its own which can have its own priority. An urgent job can then preempt a long one. Real-time controllers are usually written this way
- multi-threaded executor: Shares a pool of threads among all the tasks.

_bitsim_ supports the first two with `Executor::SINGLE_THREADED` and `Executor::THREAD_PER_TASK` which is the default.


Let's change our hello-world example above so that we see the two executors in action. Both tasks are now in one process, and only
its executor and the priority of the urgent task change between the two runs. A hello world job computes for 10 ms and has a deadline of 20 ms. An urgent job is released 4 ms after it,
computes for 4 ms and has a deadline of 6 ms.
The full code is in the example \ref bitsim_example_hello_world_executors "hello_world_executors".

```cpp
process.executor = executor;
process.policy = SchedulingPolicy::FIFO;
process.priority = PROCESS_PRIORITY;

// ...

urgent.priority = urgent_priority;

// ...

// One thread has one priority, the process's: a task cannot have its own
run_with_executor("SINGLE_THREADED", Executor::SINGLE_THREADED, SAME_AS_PROCESS);
run_with_executor("THREAD_PER_TASK", Executor::THREAD_PER_TASK, URGENT_PRIORITY);
```

Running the example above produces the following output:

```
SINGLE_THREADED
Hello world from job 0 at 0 s
Urgent work from job 0 at 0.01 s
Hello world from job 1 at 0.5 s
Urgent work from job 1 at 0.51 s
hello_world: R = 10 ms, deadlines missed: 0 of 2
urgent: R = 10 ms, deadlines missed: 2 of 2
t [ms]               500       510       
urgent (core0)       ....------!###......
hello_world (core0)  ##########..........

THREAD_PER_TASK
Hello world from job 0 at 0 s
Urgent work from job 0 at 0.004 s
Hello world from job 1 at 0.5 s
Urgent work from job 1 at 0.504 s
hello_world: R = 14 ms, deadlines missed: 0 of 2
urgent: R = 4 ms, deadlines missed: 0 of 2
t [ms]               500       510       
urgent (core0)       ....####............
hello_world (core0)  ####----######......
```

So what does the above output tell us?  With one thread urgency doesn't count. Under `SINGLE_THREADED`, the urgent job waited 6 ms for the hello world job to finish and then ran for 4 ms. It responded in 10 ms against a 6 ms deadline. The core's scheduler couldn't help here because it sees only one thread. In the first hello-world, the urgent task got the core first because it was in a process of its own.

A thread per task allows preemption but priority decides who wins. Under `THREAD_PER_TASK`, the urgent job interrupted the other and responded in 4 ms. The executor alone isn't enough; with equal FIFO priorities the urgent job would still have waited. You can check this by passing `SAME_AS_PROCESS` in the second run. The urgent task should go back to 10 ms.

Preemption moves the waiting, it doesn't remove it. The core did 14 ms of work per period in both runs. The urgent job got 6 ms faster, and the hello world job got 4 ms slower (10 to 14 ms). That was a good trade only because the hello world job had room to spare, with a 20 ms deadline.

On a robot for example  this can be the case of a motor controller sharing a process with a planner. In a single-threaded ROS 2 node, one long planning callback can make the controller late regardless of how important it is. You can give the controller its own higher-priority thread, or move it to another process or core.

The simulation doesn't show the cost of `THREAD_PER_TASK`; a job can be interrupted halfway so data shared between tasks needs protecting e.g. using a mutex. With a single thread, the process's tasks never interleave so they don't need that between themselves.

### Scheduling policies

So when we use many threads how do we choose which thread to execute? This is where  the scheduler and scheduling policies come into play.
_bitsim_ supports the following scheduling policies: 


| Policy | Linux name   |How it chooses | Typical use |
| ------ |--------------| -------------- | ----------- |
| `FIFO` | `SCHED_FIFO` |the highest priority (1 to 99) runs until it finishes or blocks; a higher one preempts it | control loops and drivers: real time |
| `ROUND_ROBIN` | `SCHED_RR`   |as `FIFO`, but threads of equal priority take turns in time slices | real-time threads of equal importance |
| `NORMAL` (the default) |  `SCHED_OTHER`   | a fair share of the core, weighted by the `nice` value (-20 to 19): the thread that has had least of its share runs next, for a slice | everything else: what a process gets by default |


A scheduling policy matters when more than one thread is used on the same core at the same time.  If only one thread is ready the scheduler has nothing to choose, and every policy gives the same result. So having many threads isn't enough by itself:

- Threads on different cores don't compete. In `processes_and_policies`, moving the planner to `core1` removed its effect on the controller without changing any policy.
- Threads that are never ready together don't compete either. If `hello_b` were released after `hello_a` had finished all the charts in my trial would look like plain uninterrupted runs.

It also isn't about the number of threads in your process. The scheduler looks at all the threads on the core whichever process they belong to. A `SINGLE_THREADED` process has one thread but its policy still matters if another process shares its core. On a real robot there are always other threads around too coming from the operating system, logging, the network and so on.

Let's see an example. This continues the hello-world example by accounting for different policies. Two processes on one core,
`hello_a` and `hello_b`, have one job each of 12 ms. A `ROUND_ROBIN` slice is 3 ms.
The full code is in the example \ref bitsim_example_hello_world_scheduling_policies "hello_world_scheduling_policies".


```cpp
// A real-time policy, FIFO or ROUND_ROBIN, takes a priority
process.policy = policy;
process.priority = PRIORITY;

// ...

// NORMAL takes a nice value, and no priority
process.policy = SchedulingPolicy::NORMAL;
process.nice = nice;
```

Running the extended example produces the following:

```
1. FIFO, equal priorities
Hello world from hello_a at 0 ms
Hello world from hello_b at 12 ms
hello_a: R = 12 ms
hello_b: R = 24 ms
t [ms]           0         10        20        
hello_a (core0)  ############..................
hello_b (core0)  ------------############......

2. ROUND_ROBIN, equal priorities
Hello world from hello_a at 0 ms
Hello world from hello_b at 3 ms
hello_a: R = 21 ms
hello_b: R = 24 ms
t [ms]           0         10        20        
hello_a (core0)  ###---###---###---###.........
hello_b (core0)  ---###---###---###---###......

3. NORMAL, equal nice values
Hello world from hello_a at 0 ms
Hello world from hello_b at 3 ms
hello_a: R = 24 ms
hello_b: R = 21 ms
t [ms]           0         10        20        
hello_a (core0)  ###------######------###......
hello_b (core0)  ---######------######.........

4. NORMAL, hello_b at nice 5
Hello world from hello_a at 0 ms
Hello world from hello_b at 4.52097 ms
hello_a: R = 16.4371 ms
hello_b: R = 24 ms
t [ms]           0         10        20        
hello_a (core0)  #####--#####-###..............
hello_b (core0)  -----##-----#---########......

5. hello_a NORMAL, hello_b FIFO and 4 ms later
Hello world from hello_a at 0 ms
Hello world from hello_b at 4 ms
hello_a: R = 24 ms
hello_b: R = 12 ms
t [ms]           0         10        20        
hello_a (core0)  ####------------########......
hello_b (core0)  ....############..............

```

The main lesson is that when several threads are ready on the same core the scheduling policy decides who waits not how much work gets done. The core finished its 24 ms of work at 24 ms in all five runs, but hello_a responded anywhere from 12 to 24 ms.

1. `FIFO` doesn't share between equals (run 1). `hello_a` ran to the end and `hello_b` waited for all of it. That's predictable but a long job holds up every other thread of equal or lower priority.
2. Taking turns helps jobs start early, not finish early (run 2). With `ROUND_ROBIN`, `hello_b` started at 3 ms instead of 12, but still finished at 24. `hello_a` finished 9 ms later than under `FIFO`. On average, sharing made the response times worse here.
3. `NORMAL` is fair not on time (run 3). Both threads got an equal share, but neither got any promise about when it would finish. This is what a process gets if you don't choose a policy.
4. `nice` sets a share, not a priority (run 4). At `nice` 5, `hello_b` got about a quarter of the core while both were competing. It ran less, but it still ran, and `hello_a` still had to wait for it at times.
5. Real time always beats `NORMAL` (run 5). `hello_b` interrupted `hello_a` as soon as it was released and responded in 12 ms, exactly its own execution time. Even the lowest real-time priority would have done this.

On a robot, this suggests:
- Control loops and drivers: use `FIFO` with priorities that reflect their urgency.
- Planning, mapping and logging: leave them at `NORMAL` and use nice to balance them.
- Real-time threads: keep their jobs short. One that never sleeps would starve every `NORMAL` thread on its core.

To work out by hand whether every deadline is met, before simulating, see
\ref bitsim_analysing_a_schedule "the appendix".

### Topics, latency and data age

Tasks can communicate via messages published on a given topic.
A topic thus is a named channel that tasks use to send each other messages. Examples of topics include `/imu`, `/pose` or `/cmd_vel`. 
One task publishes messages on it and any task that subscribes to it receives them. It's the same idea as a topic in ROS 2 or MQTT.
This allows tasks to be decoupled. Let's see how to specify topics and have tasks publish and subscribe to them.
The full code is in the example \ref bitsim_example_hello_world_topics "hello_world_topics".

A task that publishes advertises the topic in `setup()`, and publishes on it in `run()`:

```cpp
// The talker
void TalkerTask::setup(TaskContextBase &context)
{
    hello_ = context.advertise<std::string>(HELLO_TOPIC);
}

void TalkerTask::run(TaskContextBase &context)
{
    const std::string text = "Hello world " + std::to_string(context.job());
    std::cout << to_ms(context.now()) << " ms, talker: publishes '" << text << "'\n";
    context.publish(hello_, text);
}
```

A task that reads subscribes to the topic in `setup()`. In `run()`, `latest()` gives the newest message:

```cpp
// The listener
void ListenerTask::setup(TaskContextBase &context)
{
    hello_ = context.subscribe<std::string>(HELLO_TOPIC);
}

void ListenerTask::run(TaskContextBase &context)
{
    if (const auto message = context.latest(hello_))
    {
        std::cout << to_ms(context.now()) << " ms, listener: '" << message->value() << "', stamped "
                  << to_ms(message->stamp) << " ms\n";
    }
}
```

The `LoggerTask` subscribes in the same way, but uses `take()`, which gives every message queued since its last job.

The configuration of a topic has its name, the messages a subscriber queues, and the time a message takes:

```cpp
TopicConfig make_topic()
{
    TopicConfig topic;
    topic.name = HELLO_TOPIC;
    topic.depth = QUEUE_DEPTH;
    topic.same_core_latency = MESSAGE_LATENCY;
    return topic;
}
```

The logger is periodic. The listener is instead released by each message, as `TaskConfig::triggers` names the topic:

```cpp
task.triggers = {topic};
```

The `TalkerTask` publishes on the `/hello` topic. The `ListenerTask` and the `LoggerTask` subscribe to this topic. Running the example above produces the following:

```
0 ms, talker: publishes 'Hello world 0'
2 ms, listener: 'Hello world 0', stamped 0 ms
10 ms, talker: publishes 'Hello world 1'
12 ms, listener: 'Hello world 1', stamped 10 ms
20 ms, talker: publishes 'Hello world 2'
22 ms, listener: 'Hello world 2', stamped 20 ms
30 ms, talker: publishes 'Hello world 3'
32 ms, listener: 'Hello world 3', stamped 30 ms
35 ms, logger: 'Hello world 0' 'Hello world 1' 'Hello world 2' 'Hello world 3'

t [ms]            0         10        20        30        
talker (core0)    #.........#.........#.........#........
listener (core0)  ..#.........#.........#.........#......
logger (core0)    ...................................#...

```

A message takes time from its publisher to its subscriber. Notice that a topic has a queue depth (see `QUEUE_DEPTH` in the example above.  _bitsim_'s default is also 10, so leaving it out would give the same result). When it is full the oldest message is dropped.  To see that, set `QUEUE_DEPTH=2`, then build and run again. The logger should then print only the last two messages:

```
35 ms, logger: 'Hello world 2' 'Hello world 3'
```

The listener's output wouldn't change because it never has more than one message waiting.


### Data flow, data age and chains

In _bitsim_ data flows through chains of tasks, from a sensor to the motors. Below is an example of setting up a data chain.
The full code is in the example \ref bitsim_example_hello_world_chain "hello_world_chain".


```cpp
// The controller passes the newest reading on as a command
void ControllerTask::run(TaskContextBase &context)
{
    if (const auto reading = context.latest(reading_))
    {
        context.publish(command_, reading->value());
    }
}
```

A chain is the path that the data takes, given by its topics in order. It is added to the simulation with `add_chain()`:

```cpp
ChainConfig make_chain()
{
    ChainConfig chain;
    chain.name = CHAIN;
    chain.topics = {READING_TOPIC, COMMAND_TOPIC};
    return chain;
}
```

The report then has the latency and the data age of the chain:

```cpp
const ChainStats &chain = report.chain(CHAIN);
chain.mean_latency(); // end to end [s]
chain.mean_age();     // of the data [s]
```

End-to-end latency is how long the robot takes to react to a reading. Data age is how old the data is when the motor gets it.
The sensor publishes a reading every 10 ms, and the motor acts on every command. A job of the sensor or the motor computes for 1 ms,
one of the controller for 2 ms, and a message takes 1 ms. The controller is released in a different way in each of the three runs.

Running the example above produces the following:

```
1. The controller every 20 ms, with the sensor
24 ms: the motor acts on 'hello 1'
44 ms: the motor acts on 'hello 3'
sensor: R = 1 ms
controller: R = 3 ms
motor: R = 1 ms
end-to-end latency: mean 19, max 24 ms
data age: mean 14, max 14 ms
t [ms]              20        30        40        
sensor (core0)      #.........#.........#.........
controller (core0)  -##.................-##.......
motor (core0)       ....#...................#.....

2. The controller every 20 ms, 2 ms after the sensor
5 ms: the motor acts on 'hello 0'
25 ms: the motor acts on 'hello 2'
45 ms: the motor acts on 'hello 4'
sensor: R = 1 ms
controller: R = 2 ms
motor: R = 1 ms
end-to-end latency: mean 9, max 15 ms
data age: mean 5, max 5 ms
t [ms]              20        30        40        
sensor (core0)      #.........#.........#.........
controller (core0)  ..##..................##......
motor (core0)       .....#...................#....

3. The controller woken by each reading
5 ms: the motor acts on 'hello 0'
15 ms: the motor acts on 'hello 1'
25 ms: the motor acts on 'hello 2'
35 ms: the motor acts on 'hello 3'
45 ms: the motor acts on 'hello 4'
55 ms: the motor acts on 'hello 5'
sensor: R = 1 ms
controller: R = 2 ms
motor: R = 1 ms
end-to-end latency: mean 5, max 5 ms
data age: mean 5, max 5 ms
t [ms]              20        30        40        
sensor (core0)      #.........#.........#.........
controller (core0)  ..##........##........##......
motor (core0)       .....#.........#.........#....

```

Response times don't show the problem. In run 1, the response times and messages add up to only 7 ms, but the data is 14 ms old. The controller starts 1 ms before the new reading arrives, so it uses the previous one. Fresh data doesn't mean a fast reaction. Run 2 has the same data age as run 3, but it uses only every second reading, so the others wait up to 15 ms.  Waking the controller has a cost. In run 3 it runs twice as often.
 

### Process clocks and their synchronisation

Each process has its own clock. It stamps the process's messages and releases its periodic tasks.
A process's clock reads:


\f[
c(t) = c_0 + (1 + \rho)\,t
\f]


where \f$c_0\f$ is the offset and \f$\rho\f$ is the drift. You can access the clock of a process via:

```cpp
process.clock.offset = -0.020;    // 20 ms behind
process.clock.drift_ppm = -1000.0; // loses 1 ms every second
```

The default is a perfect clock. The formula above leaves out the noise on each reading, which you can set
with `process.clock.jitter` its standard deviation in seconds.

To fuse data from several processes or computers, their clocks must be synchronised. There are various protocols to do so:

-  NTP or Network Time Protocol: the one your laptop most likely uses to set its clock over the internet. It runs in software and needs no special hardware.
-  PTP or  Precision Time Protocol (IEEE 1588): made for local networks that need much better accuracy, such as in factories or for lidars and cameras on a robot. It gets its best results when the network cards, and ideally the switches, timestamp the messages in hardware.

In _bitsim_, the clock_sync tasks do a simple form of the NTP exchange over topics. There's no PTP.
Here is an example. The full code is in the example \ref bitsim_example_hello_world_clocks "hello_world_clocks".

```cpp
// The listener works out the age of each message when it reads it
void ListenerTask::run(TaskContextBase &context)
{
    for (const auto &message : context.take(hello_))
    {
        computed_ages_.push_back(context.now() - message.stamp);
        true_ages_.push_back(context.now() - message.origin);
    }
}
```

The `stamp` is the time the talker's clock gave, which is all that a real listener has. The `origin` is the true time, which only
a simulation knows. The talker sends a message every second, and a message takes 2 ms.

Running the example above produces the following:

```
1. A perfect clock
  true age [ms]:          2.0   2.0   2.0   2.0   2.0
  computed age [ms]:      2.0   2.0   2.0   2.0   2.0
2. 20 ms behind
  true age [ms]:          2.0   2.0   2.0   2.0   2.0
  computed age [ms]:     22.0  22.0  22.0  22.0  22.0
3. 20 ms behind, 1000 ppm slow
  true age [ms]:          2.0   2.0   2.0   2.0   2.0
  computed age [ms]:     22.5  23.5  24.5  25.5  26.5
4. As 3, NTP steps the clock
  true age [ms]:          2.0   2.0   2.0   2.0   2.0
  computed age [ms]:     22.5   2.5   2.5   2.5   2.5
  offset by NTP [ms]:       21.0   1.0   1.0   1.0
5. As 4, NTP corrects its rate too
  true age [ms]:          2.0   2.0   2.0   2.0   2.0
  computed age [ms]:     22.5   2.5   2.0   2.0   2.0
  offset by NTP [ms]:       21.0   1.0   0.0   0.0
6. As 5, the request takes 6 ms, the answer 2
  true age [ms]:          2.0   2.0   2.0   2.0   2.0
  computed age [ms]:     22.5   0.5   0.0   0.0   0.0
  offset by NTP [ms]:       23.0   1.0   0.0   0.0

```

#### Correcting clocks

In the example above, every message really takes 2 ms but the listener computes its age from the
stamp, which the talker's clock gave. The first three runs show what a wrong clock does:

- An offset is a constant error: with the clock 20 ms behind a message always looks 22 ms old
  (run 2).
- A drift is an error that grows: at -1000 ppm, by 1 ms every second (run 3).

A task can correct the clock of its process:

```cpp
context.correct_clock({step, rate_ppm}); // jump by step [s], and run faster by rate_ppm from then on
```

The step removes the offset, and the rate the drift. The correction takes effect when the job
finishes and from then on the process's periodic tasks follow the corrected clock.

To know how much to correct, the process compares its clock with that of another process. As in NTP,
the process to correct is the client: it sends a request and the server answers. This gives four
times:

| Time | What happens | Read on the clock of |
| ---- | ------------ | -------------------- |
| \f$t_1\f$ | the request is sent | the client |
| \f$t_2\f$ | the request arrives | the server |
| \f$t_3\f$ | the answer is sent | the server |
| \f$t_4\f$ | the answer arrives | the client |

If the request and the answer take equally long the server's clock is ahead of the client's by

\f[
\theta = \frac{(t_2 - t_1) + (t_3 - t_4)}{2}
\f]

_bitsim_ has three tasks that do this over two topics, one for the requests and one for the answers.
In the example, the talker's process asks the listener's for the time:

| Task | Process | Released | Does |
| ---- | ------- | -------- | ---- |
| `ClockSyncRequestTask` | the client, `talker` | periodically | sends a request |
| `ClockSyncServerTask` | the server, `listener` | by each request | answers it |
| `ClockSyncClientTask` | the client, `talker` | by each answer | works out \f$\theta\f$ and corrects the clock |

```cpp
sim.add_task(make_periodic_task("sync_timer", "talker", SYNC_OFFSET),
             std::make_shared<ClockSyncRequestTask>(ClockSyncRequestConfig{REQUEST_TOPIC, "talker"}))
    .add_task(make_triggered_task("sync_server", "listener", REQUEST_TOPIC),
              std::make_shared<ClockSyncServerTask>(REQUEST_TOPIC, RESPONSE_TOPIC))
    .add_task(make_triggered_task("sync_client", "talker", RESPONSE_TOPIC), client);
```

The last three runs show the result:

- Stepping the clock (run 4) removes the offset. The clock still drifts between two corrections, so
  each one finds another 1 ms. The messages are sent half way between two corrections, and look
  0.5 ms too old.
- Correcting the rate too (run 5), with `ClockSyncClientConfig::correct_rate`, removes the drift.
  From the third message on, the listener computes the true age.
- A request slower than its answer (run 6) breaks the assumption behind the formula, and half of
  the difference stays on the clock: (6 - 2) / 2 = 2 ms. The messages look 0 ms old, and the client
  cannot tell, since the offset it measures is 0. A real network has the same problem.

In a stack file, the three tasks are the types `clock_sync_request`, `clock_sync_server` and
`clock_sync_client`. For example, the client:

```json
{"name": "sync_client", "process": "talker", "type": "clock_sync_client",
 "response": "/sync/response", "client": "talker", "correct_rate": true,
 "triggers": ["/sync/response"]}
```

\ref bitsim_example_clock_sync uses them in a stack file, for a camera whose images are paired with
the wrong IMU readings until its clock is corrected.

## Describing a stack

We have seen several examples of software stacks so far. The stack descriptions can be done either in code or in a json format as shown below:


```json
{
  "ideal": false,
  "cores": ["core0", "core1"],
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
    {"name": "imu_driver", "process": "drivers", "period": 0.005, "priority": 90,
     "execution": {"constant": 0.0005}},
    {"name": "controller", "process": "control", "period": 0.01,
     "execution": {"uniform": [0.001, 0.002]}},
    {"name": "planner", "process": "navigation", "period": 1.0,
     "execution": {"normal": {"mean": 0.08, "std_dev": 0.02, "min": 0.04, "max": 0.2}}}
  ]
}
```

These tasks only take time. To give a task code, add a `"type"`; the guide below shows how, and how to add a robot and
chains.

\ref bitsim_stack_file_guide "Describing a stack in a file" has a template to start from, every field, and
the stack of a mobile robot built step by step. Its files come with the example
\ref bitsim_example_hello_world_stack_file "hello_world_stack_file".


## An application on the stack

So far our tasks printed messages or passed them on. On a robot some of the code has to decide what the
robot does; e.g. follow a path, avoid an obstacle and stop at the goal. In _bitsim_ that code is an application.

Its base class is `RobotApp<RobotInterface>`, a template on the robot's interface: a class, derived from
`RobotInterfaceBase`, that says what an application can see of the robot and tell it what to do. Each kind of robot
has its own.

We need this concept because an application has no loop, reads no clock, and knows the
robot only through its interface. Without this separation, the
code that decides ends up mixed with the code that steps the simulation or talks to the motors and has to be
written again for the real robot. 

Let's create an application, for a robot that can only talk. The full code is in the example
\ref bitsim_example_hello_world_app "hello_world_app".

**1. The interface.** It says what an application can do with the robot. This robot can say something, and
tell how many times it has:

```cpp
// What an application sees of the robot, and can tell it to do
class HelloWorldInterfaceBase : public RobotInterfaceBase
{
  public:
    // Command the robot to say something
    virtual void say(const std::string &text) = 0;

    // How many times it has said something
    virtual uint_t n_said() const = 0;

  protected:
    HelloWorldInterfaceBase() = default;
};
```

**2. The robot.** It implements the interface. `sensors()` and `stop()` come from `RobotInterfaceBase`: every
robot has them.

```cpp
// A robot that has the interface. It speaks on the terminal; another could have a loudspeaker
void HelloWorldRobot::say(const std::string &text)
{
    std::cout << "Robot: " << text << "\n";
    ++n_said_;
}

void HelloWorldRobot::stop() { std::cout << "Robot: stopped\n"; }
```

**3. The application.** It is a `RobotApp` for that interface. `step()` is one decision: it looks at the robot,
commands it, and returns. It must not loop or sleep.

```cpp
// The application: it decides what the robot says, and when it is finished
class HelloWorldApp final : public RobotApp<HelloWorldInterfaceBase>
{
  public:
    // How often step() is called [s]
    real_t control_period() const override { return CONTROL_PERIOD; }

    // Look at the robot, decide, and command it
    void step(real_t t, HelloWorldInterfaceBase &robot) override;

    // Whether the application has finished
    bool done() const override { return done_; }

  private:
    bool done_{false};
};

void HelloWorldApp::step(real_t t, HelloWorldInterfaceBase &robot)
{
    std::cout << "App, at " << t << " s: times the robot has spoken: " << robot.n_said() << "\n";
    if (robot.n_said() == N_GREETINGS)
    {
        done_ = true;
        return;
    }
    robot.say("Hello world");
}
```

**4. Running it.** A `Runner` has the loop. It calls `step()` every control period until the application is
done, and then stops the robot:

```cpp
HelloWorldRobot robot;
// Waiting steps the simulation. Nothing of this robot changes with time, so a step does nothing
SimulationClock clock(SIMULATION_STEP, [](real_t) {});
Runner<HelloWorldInterfaceBase> runner(clock, robot);

HelloWorldApp app;
runner.run(app, {TIME_LIMIT});
```

Running the example produces the following:

```
App, at 0 s: times the robot has spoken: 0
Robot: Hello world
App, at 0.5 s: times the robot has spoken: 1
Robot: Hello world
App, at 1 s: times the robot has spoken: 2
Robot: Hello world
App, at 1.5 s: times the robot has spoken: 3
Robot: stopped
```

The functions of an application are:

| Function | Required | Called |
| -------- | -------- | ------ |
| `control_period()` | yes | by the runner to know how often to call `step()` |
| `step(t, robot)` | yes | every control period |
| `setup(robot)` | no | once, before the first step |
| `on_sensors(read, t)` | no | when sensors of the robot have been read |
| `done()` | no | to know whether to end. If left out the application runs until its time is up |
| `teardown(robot)` | no | once, at the end. If left out it stops the robot |

### The clock of the Runner

The `Runner` above is given a clock. It uses it for two things: to know the time which it passes to
`step()` and to wait until the next step. Both are the functions of the abstract class `Clock`:

```cpp
class Clock
{
  public:
    virtual ~Clock() = default;
    virtual real_t now() const = 0;            // the time now [s]
    virtual void wait_until(real_t t) = 0;     // return once the time is t
};
```

What waiting means is what makes a run a simulation or a real one. _bitsim_ has two clocks:

| Clock | Waiting | Use it |
| ----- | ------- | ------ |
| `SimulationClock` | steps the simulation, with the function it is given, until the time is reached | with a simulated robot |
| `RealTimeClock` | sleeps | on the robot's computer |

To run the application in real time only the clock changes:

```cpp
RealTimeClock clock;
Runner<HelloWorldInterfaceBase> runner(clock, robot);
```

The robot says the same three greetings, but the run now takes 1.5 s instead of a few microseconds, and the
times are those of a real computer: the second step comes at 0.50009 s, not at 0.5. A `RealTimeClock` also
says whether the computer keeps up: `n_overruns()` counts the waits for a time that had already passed.

A simulation can keep pace with real time too, for example to watch it. A third argument says how fast to run:
1 is real time, 2 twice as fast, and 0, the default, as fast as possible:

```cpp
SimulationClock clock(SIMULATION_STEP, [](real_t) {}, 1.0);
```

You can also write a clock of your own, by deriving from `Clock`. This one jumps straight to the time it is
asked to wait for, which is all that a test without a simulation needs:

```cpp
class JumpingClock final : public Clock
{
  public:
    real_t now() const override { return now_; }
    void wait_until(real_t t) override { now_ = std::max(now_, t); }

  private:
    real_t now_{0.0};
};
```

Do not confuse this clock with that of a process, in "Clocks and their synchronisation" above. The `Runner`'s
clock makes time pass and there is one for the whole application. A process's clock `ProcessConfig::clock`
only says how wrong a process of a simulated stack reads the time and you set its values rather than write a
class.


## Running it for real

So far the stack was simulated; how long a job computes and how long a message travels were numbers that we
wrote in the stack file. The same stack file and the same tasks can also run for real on a computer and in
real time. There are two reasons to do it; to measure those numbers and to run the robot. _bitsim_ has three
classes that run a stack file, and all give the same `StackReport`:

| | `StackSimulation` | `StackRunner` | `StackLauncher` |
| --- | --- | --- | --- |
| Runs the stack | in simulated time | on threads of the program | each process as a process of the computer |
| Time a job computes | the file's `"execution"` | measured | measured |
| Latency of a message between processes | the file's `"latency"` | almost none: messages stay in memory | measured |
| Messages lost | as the file's topics say | none | those really lost |
| Clock errors | the file's `"clock"` | not used | not used |
| Cores, policies and priorities | the file's | the operating system's, unless asked | the operating system's, unless asked |

The example \ref bitsim_example_hello_world_for_real "hello_world_for_real" uses all three. A talker says hello
every 20 ms, and a listener in another process computes for each message. We guess in the stack file that this
takes 1 ms.

### On threads

A `StackRunner` runs the tasks on threads of the program:

```cpp
const auto runner = StackRunner::from_file("hello_world_for_real.json", StackContext{}, StackRunnerOptions{});
const StackReport report = runner->run(2.0);
report.task("listener").execution_times; // the CPU time of every job [s]
```

Two things differ from a simulation:

- The tasks run at the same time. What they share other than topics, for example the robot, needs a lock.
- The robot is real. A stack file with `"ideal": true`, or a context with a simulated robot (a `plant`), is
  refused.

### As processes

A `StackLauncher` starts a process of the computer for each process of the stack file. If one crashes, it does
not take the memory of the others with it, and messages really travel between them:

```cpp
MessageRegistry::register_type<Hello>("hello"); // the type of the messages that cross processes
const StackReport report = StackLauncher::from_file("hello_world_for_real.json").run(2.0);
report.topic("/hello").latency_percentile(0.5); // measured, from one process to the other [s]
```

It needs three things:

- A transport in the stack file: `"transport": {"type": "unix_socket"}`, or `{"type": "mqtt"}`, the
  default, which needs a broker. With Mosquitto, put `set_tcp_nodelay true` in its configuration: without it,
  messages every 5 ms took 11 ms instead of 0.5 in \ref bitsim_example_stack_in_processes.
- Registered message types for the topics that cross processes: a message leaves as bytes and has to be
  read back.
- No other threads in the program when it launches. A simulation can leave some behind: with OpenMP, as in
  a build with Chrono, matrix products do. So launch first, and simulate after.

If the tasks need a robot, give the launcher a function that makes the context of a process from its name. It
is called in each process, so the robot is made in the one that uses it:

```cpp
const auto launcher = StackLauncher::from_file(
    "stack.json", [](const std::string &process) { return make_context(process); });
```

If a process fails the others are stopped and `run()` throws, saying which one and why.

### Measure, then simulate

A real run tells how long the jobs take, but it takes real time and needs the computer. A simulation is quick
and can try any period core or priority but it is only as good as its execution times. So use both: measure
once and give the measured times to the simulation, which replays them:

```cpp
task["execution"] = {{"samples", report.task("listener").execution_times}};
```

This is what the example prints on a laptop with 8 cores. Runs 2 to 4 change each time:

```
The listener, times in ms             jobs   computes: mean   response: max   late   latency of /hello: median
1. simulated, guessed time             100            1.000           1.000      0                        0.500
2. for real, on threads                100            4.860           7.488      0                        0.001
3. for real, as processes              100            4.425          27.298      2                        0.209
4. simulated, times measured in 2      100            4.860           7.331      0                        0.500
```

\image html software_stack_for_real.png "The first 0.1 s of the four runs" width=100%

- The guess of 1 ms was wrong: the listener computes for more than 4 ms. Run 1 simulates a stack that does
  not exist.
- Run 4 is close to run 2: its jobs are as long one by one and the longest response is 7.3 ms instead of
  7.5.
- Real times vary: in run 3 a job took 27 ms to finish and two missed their deadline of 10 ms after the
  part that the figure shows. A deadline that is met in one run is not one that is always met.

Measure on the computer that the stack will run on: a laptop's times are not a board's.
\ref bitsim_example_simulated_and_real does the same with a larger stack.

### Applying the cores and priorities

By default the operating system places the threads where it likes, and does not use the cores, policies and
priorities of the stack file. To apply them:

```cpp
StackRunnerOptions options;
options.apply_scheduling = true;
```

Every core with a process then needs a `"cpu"` the number of a CPU of the computer:
`{"name": "core0", "cpu": 2}`. The real-time policies `FIFO` and `ROUND_ROBIN`, also need the user to have the
right to use them. If not everything can be applied the run does not start and _bitsim_ throws an error.

### Reading the results

A run's `StackReport` has

- the trace: every release, start, preemption, resumption, finish, missed deadline, message,
  drop and loss, with its time, task, job, process, core and topic; `write_trace()` writes it to a
  CSV file;
- per task: the jobs released and finished, the deadlines missed, response times (minimum,
  mean, maximum, percentiles), the delay from release to start, the time on the core, and the age
  of the data behind each input;
- per topic: messages published, delivered, dropped and lost, latency and data age;
- per core: load and context switches;
- per chain, a path of topics from a sensor to the motors given in the stack file's `"chains"`
  or by `add_chain()`: the end-to-end latency of each reading, from it to the first command that
  acted on it or on a newer one, and the data age of each end, mean, maximum and percentiles;
- per process, when a clock was corrected: the corrections, the drift and the clock's error at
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

\anchor bitsim_software_stack_components
## The components of the runtime

All of the above is in the directory `runtime` of `src/bitsim`, and the namespace `bitsim::runtime`. The figure shows its components, and the main ways in
which they use each other. It is the third level of \ref bitsim_architecture "the architecture of bitsim". What is dashed is optional: it needs Chrono.

\image html components_runtime.svg "The components of the runtime" width=100%

| Component | Meant for | Classes |
| --------- | --------- | ------- |
| Stack description | saying what a stack is made of, in code or in a file | \ref bitsim::runtime::CoreConfig "CoreConfig", \ref bitsim::runtime::ProcessConfig "ProcessConfig", \ref bitsim::runtime::TaskConfig "TaskConfig", \ref bitsim::runtime::TopicConfig "TopicConfig", \ref bitsim::runtime::ChainConfig "ChainConfig", \ref bitsim::runtime::ExecutionTimeBase "ExecutionTimeBase", \ref bitsim::runtime::TaskRegistry "TaskRegistry" |
| Stack simulation | running a stack in simulated time | \ref bitsim::runtime::StackSimulation "StackSimulation" |
| Stack on threads | running a stack for real, in one program | \ref bitsim::runtime::StackRunner "StackRunner" |
| Stack as processes | running a stack for real, each process on its own | \ref bitsim::runtime::StackLauncher "StackLauncher" |
| Report | saying what happened in a run | \ref bitsim::runtime::StackReport "StackReport" |
| Process clocks | the clock that each simulated process reads | \ref bitsim::runtime::ProcessClock "ProcessClock" |
| Task interface | writing a task, and its topics | \ref bitsim::runtime::TaskBase "TaskBase", \ref bitsim::runtime::TaskContextBase "TaskContextBase" |
| Ready-made tasks | tasks that many stacks need | \ref bitsim::runtime::SensorTask "SensorTask", \ref bitsim::runtime::DiffDriveAppTasks "DiffDriveAppTasks", \ref bitsim::runtime::ClockSyncClientTask "ClockSyncClientTask" |
| Application | writing what a robot does, and running it | \ref bitsim::runtime::RobotApp "RobotApp", \ref bitsim::runtime::Runner "Runner", \ref bitsim::runtime::Clock "Clock" |
| Robot interfaces | what an application sees of a robot | \ref bitsim::runtime::RobotInterfaceBase "RobotInterfaceBase", \ref bitsim::runtime::DiffDriveInterfaceBase "DiffDriveInterfaceBase" |
| Robots and plants | the robot behind the interface: a real one, or one simulated with the stack | \ref bitsim::runtime::BoardDiffDriveRobot "BoardDiffDriveRobot", \ref bitsim::runtime::PlantBase "PlantBase" |

## Examples

The section `15_robot_software_stack` starts with the hello world examples of this guide:

- \ref bitsim_example_hello_world_task "hello_world_task": a task, its response time and its deadline.
- \ref bitsim_example_hello_world_executors "hello_world_executors": one thread for all the tasks of a process, or one for each.
- \ref bitsim_example_hello_world_scheduling_policies "hello_world_scheduling_policies": `FIFO`, `ROUND_ROBIN` and `NORMAL` on
  one core.
- \ref bitsim_example_hello_world_topics "hello_world_topics": publishing and subscribing on a topic.
- \ref bitsim_example_hello_world_chain "hello_world_chain": end-to-end latency and data age, from a sensor to a motor.
- \ref bitsim_example_hello_world_clocks "hello_world_clocks": offset, drift, and NTP.
- \ref bitsim_example_hello_world_stack_file "hello_world_stack_file": a stack in a file, with a template.
- \ref bitsim_example_hello_world_app "hello_world_app": a robot application, run by a `Runner`.
- \ref bitsim_example_hello_world_for_real "hello_world_for_real": a stack simulated, on threads and as processes.

The others show one effect per example:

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

## References

1. Andreas Bihlmaier, _Robotics for Programmers_, Manning Publications.

## Appendix: analysing a schedule by hand {#bitsim_analysing_a_schedule}

For tasks of fixed priority on one core, two classic results tell whether every deadline is met.
With rate-monotonic priorities, the shorter the period the higher the priority, \f$n\f$ tasks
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
