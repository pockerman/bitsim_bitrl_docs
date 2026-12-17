\page bitrl_architecture The architecture of bitrl

This page describes how bitrl is built: the layers it is made of, the few contracts that hold them
together, how a training run flows through them, and the conventions that new code follows. It is
for anyone who wants to add an environment, an algorithm or an example, or to understand why the
code looks the way it does. \ref bitrl_main "The bitrl page" lists what the library contains.

## In one paragraph

bitrl is a C++20 library, mostly of templates in headers, with one shared library, `bitrllib`, for
the code that is not. It stands on three libraries: <a href="index.html">bitsim</a> for its basic
types, logging, file input and output, threads and message transports, and for the robots it
trains; libtorch, the C++ API of PyTorch, for networks, distributions and optimizers; and TBB.
Environments implement one small interface, `make`, `reset` and `step`, and algorithms another,
`on_training_episode`, which a trainer calls episode after episode. Almost everything else, the
policies, the replay buffers, the parallel and distributed machinery, the inverse RL and the board
games, plugs into these two contracts. Gymnasium's environments run in Python, behind a REST
server, and look to bitrl like any other environment.

## Layers

@dot
digraph layers {
    rankdir=BT;
    node [shape=box, style="rounded,filled", fillcolor="#f2f2f2", fontname="Helvetica", fontsize=11];
    edge [color="#777777"];

    subgraph cluster_deps {
        label="dependencies"; style=dashed; color="#bbbbbb"; fontname="Helvetica"; fontsize=10;
        bitsim [label="bitsim\ntypes, logging, I/O, threads,\ntransports, robot dynamics"];
        torch [label="libtorch\ntensors, modules, optimizers"];
        tbb [label="TBB"];
    }
    rest [label="bitrl-rest-api\n(Python, Gymnasium)", fillcolor="#e8eef7"];

    base [label="base, maths, utils, network\nbitrl_types, logging, LP solver, distributions,\nexperience buffer, REST client, Tensorboard"];
    envs [label="envs\nEnvBase, spaces, TimeStep; grid worlds, bandits,\nGymnasium, POMDPs, multi-agent, board games"];
    rl [label="rl\npolicies, algorithms (DP, MC, TD, PG, ES, POMDP),\nIRL, games, multi-agent, distributed"];
    trainers [label="rl/trainers\nRLSerialAgentTrainer, MultiAgentTrainer"];
    examples [label="examples and tests", fillcolor="#e8f3e8"];

    base -> bitsim; base -> torch; base -> tbb;
    envs -> base; rl -> envs; rl -> base;
    trainers -> rl;
    examples -> trainers; examples -> rl; examples -> envs;
    envs -> rest [style=dashed, label=" HTTP", fontsize=9, fontname="Helvetica"];
}
@enddot

Each layer uses only those below it. bitrl never includes bitsim's Chrono code from its own headers:
the examples that train Chrono robots include it themselves, so bitrl builds and works with a bitsim
built without Chrono.

## The source tree

| Directory | What it holds |
| --------- | ------------- |
| `include/bitrl/base` | `bitrl_types.h`, which brings bitsim's types (`real_t`, `uint_t`, `DynVec`, ...) into `bitrl`, and `bitrl_log.h`, the logging macros |
| `include/bitrl/maths` | vector and matrix helpers, norms, a simplex method for linear programs, PyTorch optimizers by name, and probability distributions on tensors |
| `include/bitrl/utils` | the experience buffer, tensor helpers, the controller of iterative algorithms, concepts and traits |
| `include/bitrl/network` | the HTTP client of the REST server, and a Tensorboard writer |
| `include/bitrl/envs` | `EnvBase`, the spaces and `TimeStep`, `ParallelEnvs`, and one directory a family: `grid_world`, `connect2`, `multi_armed_bandits`, `classic_control`, `gdrl`, `gymnasium`, `pomdp`, `irl`, `multi_agent`, `board_games` |
| `include/bitrl/rl` | `EpisodeInfo`, the double Q-table, epsilon decay, learning-rate schedules, and the directories below |
| `include/bitrl/rl/policies` | tabular policies (greedy, epsilon-greedy, soft-max, uniform), network policies (`MLPPolicy`) and alpha-vector policies for POMDPs |
| `include/bitrl/rl/algorithms` | `RLSolverBase` and one directory a family: `dp`, `mc`, `td`, `pg`, `es`, `pomdp` |
| `include/bitrl/rl/trainers` | the trainers and what they share: `TrainerConfig`, `TrainingResult`, the hooks |
| `include/bitrl/rl/multi_agent`, `rl/distributed` | learners for teams of agents; the `Communicator` that distributed PPO exchanges numbers through |
| `include/bitrl/rl/irl`, `rl/games` | inverse reinforcement learning; minimax, the PUCT search and AlphaZero |
| `src/bitrl` | the non-template code, compiled into `bitrllib`, mirroring `include/bitrl` |
| `examples`, `tests` | 16 sections of examples, each with a page, and a GoogleTest program a feature |

## The contracts

### Environments

An environment derives from `EnvBase<TimeStepType, SpaceType>` (\ref bitrl::envs::EnvBase "EnvBase"):

@code{.cpp}
virtual void make(const std::string &version,
                  const std::unordered_map<std::string, std::any> &make_options,
                  const std::unordered_map<std::string, std::any> &reset_options) = 0;
virtual time_step_type reset() = 0;
virtual time_step_type step(const action_type &action) = 0;
virtual void close() = 0;
@endcode

`SpaceType` is a small struct of types and sizes, such as `ScalarDiscreteEnv<16, 4>` for 16 states
and 4 actions or `ContinuousVectorStateDiscreteActionEnv<4, 2>`, from which the environment gets its
`state_type` and `action_type` at compile time. `step` returns a
\ref bitrl::TimeStep "TimeStep": the observation, the reward, whether the episode goes on, ends or
was cut short, and a map of extra information. Algorithms state what they need of an environment
with concepts, such as `discrete_world_concept` for tabular methods, rather than with base classes,
so a template instantiated with an environment that does not fit fails to compile.

Some families extend this contract:

- **Gymnasium**, `GymnasiumEnvBase`, sends `make`, `reset` and `step` to the
  <a href="https://github.com/pockerman/bitrl-rest-api">bitrl-rest-api</a> server over HTTP with
  `RESTRLEnvClient`, so the server must be running. Nothing else in bitrl knows that the environment
  is remote.
- **Multi-agent**, `MultiAgentEnvBase`, steps with a joint action, one action an agent, and returns a
  `MultiAgentTimeStep` with an observation and a reward an agent. `DistributedAgentEnv` turns such an
  environment into a single-agent one for one participant of a distributed run: every participant
  steps its own copy with the joint action it gathers over a bitsim transport.
- **Partial observability**: POMDP environments expose their model, `DiscretePOMDPModel`, to the
  solvers that need it, and wrappers turn observations into histories, masks or one-hot vectors.
- **Board games** are not `EnvBase`s: a position is a value that `play()` changes, seen from the
  player to move (`two_player_game`), because a tree search copies positions all the time.

### Algorithms

An algorithm trains through one function and four optional hooks:

@code{.cpp}
EpisodeInfo on_training_episode(Env &env, uint_t episode);   // required
void actions_before_training_begins(Env &env);                // optional
void actions_before_episode_begins(Env &env, uint_t episode);
void actions_after_episode_ends(Env &env, uint_t episode, const EpisodeInfo &info);
void actions_after_training_ends(Env &env);
@endcode

What an episode means is the algorithm's to decide: one episode for Q-learning, a sweep over the
states for value iteration, a batch of rollouts for PPO, self-play, training and a gate for AlphaZero.
`EpisodeInfo` reports it: the reward, the number of steps, the time, a map of extra values, and
`stop_training` to end training early. Most solvers derive from
\ref bitrl::rl::algos::RLSolverBase "RLSolverBase", which declares these as virtual functions, but a
trainer only needs the functions: \ref bitrl::rl::games::AlphaZero "AlphaZero" and the multi-agent
learners have no base class.

### Trainers

\ref bitrl::rl::RLSerialAgentTrainer "RLSerialAgentTrainer" trains one algorithm and
\ref bitrl::rl::multi_agent::MultiAgentTrainer "MultiAgentTrainer" a team of agents, or one agent of
a distributed run. They share their settings, \ref bitrl::rl::TrainerConfig "TrainerConfig"
(`{.n_episodes = 500}`), their result, \ref bitrl::rl::TrainingResult "TrainingResult" with a record
of every episode, and the hooks, which they call only if the learner has them, with `if constexpr
(requires ...)`. A training run is then:

@dot
digraph run {
    rankdir=LR;
    node [shape=box, style="rounded,filled", fillcolor="#f2f2f2", fontname="Helvetica", fontsize=11];
    edge [color="#777777", fontname="Helvetica", fontsize=9];
    make [label="env.make(...)"];
    before [label="actions_before\n_training_begins"];
    ep [label="actions_before_episode_begins\non_training_episode\nactions_after_episode_ends"];
    after [label="actions_after\n_training_ends"];
    result [label="TrainingResult"];
    make -> before -> ep;
    ep -> ep [label=" n_episodes times,\n or until stop_training"];
    ep -> after -> result;
}
@enddot

Algorithms that need more than one environment, such as `ParallelPPOSolver` with its
`ParallelEnvs`, or an outer loop of their own, such as the inverse RL methods, which solve or train a
policy inside every iteration, have entry points of their own, such as `train` or `fit`.

### Policies and networks

Tabular policies derive from \ref bitrl::rl::policies::PolicyBase "PolicyBase" and choose an action
from a row of values. Deep RL uses libtorch modules directly: an actor or a critic is any
`torch::nn::Module` with the `forward` the solver calls, and `MLPPolicy` and the distributions in
`maths/statistics/distributions` (categorical, normal, Bernoulli) cover the common cases. bitrl
builds with libtorch for the CPU; `USE_CUDA` builds it with CUDA, if libtorch was.

## Parallel and distributed

Parallelism comes in layers that reuse the contracts above, described in \ref bitrl_parallel_guide "the parallel guide":

| Level | How |
| ----- | --- |
| several copies of an environment | `ParallelEnvs` steps them together on bitsim's thread pool |
| PPO from several episodes at once | `ParallelPPOSolver` collects them with `ParallelEnvs` |
| PPO over processes or machines | `DistributedPPOSolver` averages gradients through a `Communicator`, `TCPStoreCommunicator` over libtorch's TCP store |
| every agent in a process of its own | `DistributedAgentEnv`, over a bitsim `Transport` (MQTT, or `LossyTransport` to test lost messages) and its `Synchroniser` |

Every level gives the same result on one thread as on many, to the last bit, and the examples check
it.

## Conventions

- **Templates and concepts, few virtual functions.** Environments and algorithms are template
  parameters, checked by concepts where it matters. Newer code (trainers, IRL, games) asks for
  functions, not base classes; `EnvBase` and `RLSolverBase` remain the virtual roots of the older
  families.
- **Settings and results are plain structs.** Algorithms take a `...Config` struct with
  defaults, filled with designated initializers, and returns its results as structs, not through
  getters spread over a class.
- **Values for small things.** A board position, a `TimeStep` or a demonstration is a value that is
  cheap to copy; anything holding a network or a connection is not copyable.
- **Reproducible runs.** Every random choice draws from a generator seeded from a config, never from
  a global one, and `torch::manual_seed` is set where networks are made.
- **Headers.** One feature a header, `#ifndef BITRL_<PATH>_H` guards, never `#pragma once`;
  clang-format 14 (`format.sh`).
- **Logging.** `BITRL_LOG_INFO` and its siblings, through bitsim's spdlog logger, switched off as a
  whole with the CMake option `BITRL_LOG`.
- **Examples.** Every example has a page that explains it and states what it found, including what
  did not work; examples are not changed to show new features, new examples are written instead.

## Build, tests and release

- **CMake** builds `bitrllib` and installs it with its headers and a package, so another project
  uses it with `find_package(bitrl)` and `target_link_libraries(... bitrl::bitrl)`, which brings
  bitsim, libtorch and TBB with it.
- **Tests** are GoogleTest programs, one a feature, in `tests/`, registered with `bitrl_add_test`.
- **Examples** are registered with `bitrl_add_example`, which builds them only if bitsim was built
  with what they need (`REQUIRES CHRONO`) and, with `SMOKE_TEST`, runs them under ctest with small
  arguments, within ctest's 600 s also in a Debug build.
- **CI** builds and tests in Release and Debug, checks the formatting and that every example has a
  page linked from the list of examples and that Doxygen builds them without warnings
  (`ci/check_docs.sh`).
- **Releases** follow conventional commits: release-please opens the release PR and sets the
  version, and a `refactor!` or `feat!` commit makes a major version.

## Adding to bitrl

- **An environment.** Derive from `EnvBase` with a space struct from `env_types.h`, implement `make`,
  `reset` and `step`, and put it in the family's directory, with its non-template code in `src/`.
  A test that steps it, and an example in `04_environments` if it is worth showing.
- **An algorithm.** A `...Config` struct and a class with `on_training_episode` and the hooks it
  needs, templated on the environment and constrained by a concept; train it with
  `RLSerialAgentTrainer`. A test of its mechanics and of a small problem it must solve, and an
  example with a page that reports what it learnt.
- **An example.** A directory with `<name>.cpp` and `<name>.md` (a `\page bitrl_example_<name>`),
  registered with `bitrl_add_example(<name> SMOKE_TEST SMOKE_ARGS ...)` and linked from
  `examples.md`; `ci/check_docs.sh` checks the three.

## Rough edges

- Two styles live side by side: the older families derive from virtual bases, and some of their
  configs and results predate the conventions above; the newer code uses concepts and plain structs.
- `bitrl_types.h` has `using namespace bitsim;` inside `namespace bitrl`, so bitsim's names are
  visible unqualified throughout bitrl, which hides where a name comes from.
- Connect2 exists twice: as an `EnvBase` environment, `connect2::Connect2`, and as a board game,
  `board_games::Connect2Game`, with the same rules.
- The Gymnasium environments depend on a separate Python server, so their examples and tests cannot
  run in CI.
