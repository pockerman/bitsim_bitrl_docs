\page bitrl_inverse_rl_guide Inverse reinforcement learning

Reinforcement learning starts from a reward and finds the behaviour that collects the most of it.
Inverse reinforcement learning (IRL) goes the other way: it starts from behaviour, a set of
demonstrations by an expert, and finds a reward that the behaviour is good at. The term and the
problem go back to Russell (1998) and Ng and Russell (2000).

There are three reasons to want the reward and not just a copy of the behaviour:

- **Rewards are hard to write.** A reward that looks right often teaches the wrong thing: the agent
  finds a way to collect it that nobody intended, or the reward is too sparse to learn from. It is
  often easier to show the task than to score it.
- **A reward carries over better than a policy.** A policy says what to do in the states it was
  trained on. A reward says what is wanted, and a new policy can be trained on it when the
  environment changes: another map, another robot, other dynamics.
- **A reward explains the behaviour.** It says what the expert cares about, which is useful in its
  own right, for example to predict where a person will walk.

This page covers the problem, why it is harder than it looks, the main families of methods and how
to measure what they recover. The methods are the ones bitrl implements; \ref bitrl_irl_in_bitrl
"the last section" lists them.

## Imitation and inverse RL

Learning from demonstrations, or from judgements of behaviour, comes in four families:

| Family | Learns | Needs the dynamics | Main methods |
| ------ | ------ | ------------------ | ------------ |
| behaviour cloning | a policy, by supervised learning on the expert's state-action pairs | no | behaviour cloning, DAgger |
| inverse RL | a reward, then a policy trained on it | most methods solve the environment many times, so they need a model or a simulator | linear programming IRL, apprenticeship learning, maximum-margin planning, maximum-entropy IRL, deep maximum-entropy IRL |
| adversarial imitation | a policy, and in AIRL also a reward, by playing a policy against a classifier | no, they only sample the environment | GAIL, AIRL |
| learning from preferences | a reward, from comparisons or rankings of behaviour rather than an expert's demonstrations | no, the comparisons are of trajectories already recorded or sampled | T-REX, D-REX, learning from human preferences |

Behaviour cloning is the simplest and needs no environment at all, but it cannot recover from its own
mistakes. Inverse RL gives a reward that can be reused, at the cost of solving the environment again
and again. Adversarial methods sample the environment instead of solving it, so they scale to large
and continuous problems. Learning from preferences asks for less than a demonstration: only which of
two pieces of behaviour is better. Its reward can then lead to behaviour better than any it was shown.

## The problem

An environment without its reward is a Markov decision process
\f$\mathcal{M} \setminus R = (\mathcal{S}, \mathcal{A}, P, \gamma, \rho_0)\f$: states \f$\mathcal{S}\f$,
actions \f$\mathcal{A}\f$, transition probabilities \f$P(s' \mid s, a)\f$, a discount \f$\gamma\f$ and a
distribution of start states \f$\rho_0\f$. An expert acts with a policy \f$\pi_E\f$ that we do not see.
What we see is \f$m\f$ demonstrations, the trajectories

\f[
\mathcal{D} = \{\tau_1, \dots, \tau_m\}, \qquad \tau_i = (s^i_0, a^i_0, s^i_1, a^i_1, \dots, s^i_{T_i}).
\f]

IRL looks for a reward \f$R\f$ under which \f$\pi_E\f$ is optimal, or close to it, and usually also for a
policy that is good under that reward.

### Why the problem is ill-posed {#bitrl_irl_ill_posed}

Many rewards explain the same behaviour, and some of them explain every behaviour:

- **The zero reward.** Under \f$R = 0\f$ every policy is optimal, the expert's included. Any method
  must rule out such trivial answers.
- **Scaling.** Multiplying a reward by a positive constant does not change which policies are
  optimal.
- **Shaping.** For any function \f$\Phi\f$ of the state, the reward
  \f[
  R'(s, a, s') = R(s, a, s') + \gamma \Phi(s') - \Phi(s)
  \f]
  has the same optimal policies as \f$R\f$ (Ng, Harada and Russell, 1999). Demonstrations alone cannot
  tell \f$R\f$ and \f$R'\f$ apart, so a recovered reward is at best the true one up to shaping.
- **Too few demonstrations.** The expert visits only some states and takes only some actions. The
  reward in the states it never visits is not constrained at all.
- **An imperfect expert.** People and controllers make mistakes, so the demonstrations need not be
  optimal for any reward.

Ng and Russell describe the whole set of rewards for which a policy is optimal. For a finite MDP with
a reward on states, a policy that always takes action \f$a_1\f$ is optimal if and only if, for every
other action \f$a\f$,

\f[
(P_{a_1} - P_a)(I - \gamma P_{a_1})^{-1} R \succeq 0,
\f]

where \f$P_a\f$ is the transition matrix of action \f$a\f$ and \f$\succeq\f$ holds element by element.
\f$R = 0\f$ satisfies it, which is the ill-posedness in one line. Every IRL method therefore adds a
principle that picks one reward out of the set: the largest margin between the expert and other
policies, the most entropy, or the reward that best tells the expert from the learner. The methods
below differ mainly in that choice.

## Rewards made of features

Most methods do not learn a free number for every state. They describe a state by a vector of
features \f$\phi(s) \in \mathbb{R}^k\f$, such as the distance to the goal, the clearance to the nearest
obstacle or the type of floor, and learn a reward over the features. The simplest is linear:

\f[
R_w(s) = w^\top \phi(s).
\f]

A linear reward turns the return of a policy into a dot product. The *feature expectations* of a
policy are its discounted sum of features,

\f[
\mu(\pi) = \mathbb{E}\left[ \sum_{t=0}^{\infty} \gamma^t \phi(s_t) \,\middle|\, \pi \right],
\qquad
\mathbb{E}\left[ \sum_{t=0}^{\infty} \gamma^t R_w(s_t) \,\middle|\, \pi \right] = w^\top \mu(\pi),
\f]

and the expert's are estimated from the demonstrations:

\f[
\hat\mu_E = \frac{1}{m} \sum_{i=1}^{m} \sum_{t=0}^{T_i} \gamma^t \phi(s^i_t).
\f]

That gives the central idea of feature matching. If a policy has the expert's feature expectations,
it collects the same return as the expert for every linear reward, the unknown true one included.
More precisely, for any \f$w\f$ with \f$\lVert w \rVert_2 \le 1\f$,

\f[
\left| w^\top \mu(\pi) - w^\top \mu_E \right| \le \lVert \mu(\pi) - \mu_E \rVert_2,
\f]

so a policy within \f$\epsilon\f$ of the expert's feature expectations is within \f$\epsilon\f$ of the
expert's return. The features decide what can be learned: a reward that depends on something the
features do not describe cannot be recovered, however many demonstrations there are.

## Behaviour cloning

Behaviour cloning ignores rewards and dynamics. It treats the demonstrations as a labelled data set
of states and actions, and fits a policy by maximum likelihood:

\f[
\max_\theta \sum_{i=1}^{m} \sum_{t} \log \pi_\theta(a^i_t \mid s^i_t).
\f]

It is fast and needs no access to the environment, and with plenty of data in the states that
matter it works well; ALVINN, one of the first neural networks to steer a vehicle, learned this way
(Pomerleau, 1989).
Its weakness is *compounding errors*. The policy is trained only on states the expert visited. When
it makes a small mistake it reaches a state the expert never saw, where its next action is a guess,
and the mistakes add up. If the policy errs with probability \f$\epsilon\f$ in the expert's states, its
cost over an episode of \f$T\f$ steps can grow as \f$O(\epsilon T^2)\f$ (Ross and Bagnell, 2010); a
learner trained on the states it visits itself can bring that down to about \f$O(\epsilon T)\f$. DAgger (Ross, Gordon and
Bagnell, 2011) fixes this by asking the expert to label the states the learner visits, which needs
an expert that can be queried. Behaviour cloning is still the baseline every other method should
beat.

## Linear programming IRL

Ng and Russell (2000) turn the condition of \ref bitrl_irl_ill_posed "the set of rewards" into the
first IRL algorithm. They assume a finite MDP with known dynamics and the expert's whole policy, an
action \f$a_1(s)\f$ for every state, so that \f$P_{a_1}\f$ is the transition matrix of the expert's
actions. Among the rewards for which that policy is optimal, they choose the one under which it beats
the next best action by the most, summed over the states, with a penalty that prefers simple rewards:

\f[
\max_{R}\; \sum_{s \in \mathcal{S}} \min_{a \ne a_1(s)}
\Bigl[ (P_{a_1}(s) - P_a(s)) (I - \gamma P_{a_1})^{-1} R \Bigr]
- \lambda \lVert R \rVert_1
\f]

subject to the condition for every action, \f$(P_{a_1} - P_a)(I - \gamma P_{a_1})^{-1} R \succeq 0\f$,
and \f$|R(s)| \le R_{\max}\f$. Here \f$P_a(s)\f$ is the row of state \f$s\f$. With one variable
\f$t_s\f$ for the minimum in each state and one \f$u_s \ge |R(s)|\f$ for the penalty, it is a linear
program in \f$3|\mathcal{S}|\f$ variables:

\f[
\max_{R, t, u}\; \sum_s t_s - \lambda \sum_s u_s
\quad\text{s.t.}\quad
t_s \le \bigl[(P_{a_1}(s) - P_a(s))(I - \gamma P_{a_1})^{-1} R\bigr],\;
0 \le \bigl[(P_{a_1}(s) - P_a(s))(I - \gamma P_{a_1})^{-1} R\bigr],\;
-u_s \le R(s) \le u_s,\;
|R(s)| \le R_{\max}
\f]

for every state \f$s\f$ and every action \f$a \ne a_1(s)\f$. The margin rules out \f$R = 0\f$, and
\f$R_{\max}\f$ fixes the scale. The penalty weight \f$\lambda\f$ trades the margin for simplicity: as it
grows, more states get a reward of zero, until at some value the reward is zero everywhere. Ng and
Russell take \f$\lambda\f$ just below that value.

The result answers a narrow question: which reward makes this exact policy optimal by the widest
margin. With the penalty it is sparse, zero in many states and large where the policy's choices
turn on it, the goal among them; without it, the margins of some states are traded down to zero to
raise others', and those states are left with ties. A reward that explains the expert is not always
one whose best policy behaves like it. And since it is a reward of the states of this MDP, it says
little about why the expert prefers one state to another, so a reward of a state cannot be taken to
a changed environment at all; one made of features can. The method
also needs the whole policy, not demonstrations. Ng and Russell give two extensions, a reward linear
in features with the constraints sampled over states, and a version that needs only sampled
trajectories and compares the expert with a growing set of policies. The second became apprenticeship
learning.

## Apprenticeship learning

Abbeel and Ng (2004) turn feature matching into an algorithm. It does not try to recover the true
reward. It looks for a policy whose feature expectations come close to the expert's, choosing each
time the reward under which the policies found so far fall furthest short. The projection version
runs:

1. Start with any policy \f$\pi_0\f$, compute \f$\mu_0 = \mu(\pi_0)\f$ and set \f$\bar\mu_0 = \mu_0\f$.
2. At iteration \f$i \ge 1\f$, take the reward weights \f$w_i = \hat\mu_E - \bar\mu_{i-1}\f$ and the
   margin \f$t_i = \lVert w_i \rVert_2\f$. Stop if \f$t_i \le \epsilon\f$.
3. Find the optimal policy \f$\pi_i\f$ for the reward \f$R(s) = w_i^\top \phi(s)\f$, for example by value
   iteration, and compute \f$\mu_i = \mu(\pi_i)\f$.
4. Project \f$\hat\mu_E\f$ onto the line from \f$\bar\mu_{i-1}\f$ to \f$\mu_i\f$:
   \f[
   \bar\mu_i = \bar\mu_{i-1}
   + \frac{(\mu_i - \bar\mu_{i-1})^\top (\hat\mu_E - \bar\mu_{i-1})}
          {(\mu_i - \bar\mu_{i-1})^\top (\mu_i - \bar\mu_{i-1})}
     \,(\mu_i - \bar\mu_{i-1}),
   \f]
   and go back to step 2.

When the true reward is linear in the features with \f$\lVert w^* \rVert_1 \le 1\f$, the algorithm
stops after a number of iterations that depends on \f$k\f$, \f$\gamma\f$ and \f$\epsilon\f$ but not on
the number of states, and some mixture of the policies \f$\pi_0, \dots, \pi_n\f$ is within \f$\epsilon\f$ of the
expert's return. The weights \f$w_i\f$ are not an estimate of the true reward: they are the direction
in which the current policies fall short. If a single policy is needed, take the one whose feature
expectations are closest to \f$\hat\mu_E\f$, or solve a small quadratic program for the best mixture.

Maximum-margin planning (Ratliff, Bagnell and Zinkevich, 2006) is a close relative: it looks for the
reward under which the expert beats every other policy by a margin that grows with how different the
policy is.

## Maximum-entropy IRL

Feature matching leaves a choice open: many policies, and many mixtures of them, match the expert's
features. Ziebart, Maas, Bagnell and Dey (2008) resolve it with the principle of maximum entropy.
Among all distributions over trajectories that match the expert's feature counts, take the one that
commits to nothing else, the one with the most entropy. That distribution is exponential in the
return of a trajectory:

\f[
P(\tau \mid w) = \frac{1}{Z(w)} \exp\left( \sum_t R_w(s_t) \right)
\qquad \text{(deterministic dynamics)},
\f]

so trajectories with equal return are equally likely, and better trajectories are exponentially more
likely. It is a model of a *noisy* expert: it explains demonstrations that are sometimes suboptimal,
which a margin method cannot.

The weights are found by maximising the likelihood of the demonstrations,
\f$L(w) = \frac{1}{m} \sum_i \log P(\tau_i \mid w)\f$. With a linear reward \f$L\f$ is concave, and its
gradient is the difference between the expert's feature counts and the ones the model expects:

\f[
\nabla_w L = \tilde\mu_E - \sum_{s \in \mathcal{S}} D(s)\, \phi(s),
\qquad
\tilde\mu_E = \frac{1}{m} \sum_{i} \sum_{t} \phi(s^i_t),
\f]

where \f$D(s)\f$ is the expected number of visits to state \f$s\f$ under the current model. At the
optimum the gradient is zero, so the model matches the expert's feature counts exactly.

### Computing the gradient

For stochastic dynamics the right model is the maximum *causal* entropy one (Ziebart, Bagnell and Dey,
2010), which conditions each action only on the past and not on random outcomes still to come. It is
computed with a backward pass, *soft value iteration*, and a forward pass. Over a horizon of \f$T\f$
steps, with \f$V_T = 0\f$:

\f[
\begin{aligned}
Q_t(s, a) &= R_w(s) + \sum_{s'} P(s' \mid s, a)\, V_{t+1}(s'), \\
V_t(s)    &= \log \sum_{a} \exp Q_t(s, a), \\
\pi_t(a \mid s) &= \exp\bigl(Q_t(s, a) - V_t(s)\bigr).
\end{aligned}
\f]

This is value iteration with the maximum replaced by a *soft maximum*, the log-sum-exp. The policy it
gives picks better actions more often but every action sometimes. The forward pass then propagates the
start distribution through that policy:

\f[
D_0(s) = \rho_0(s), \qquad
D_{t+1}(s') = \sum_{s, a} D_t(s)\, \pi_t(a \mid s)\, P(s' \mid s, a), \qquad
D(s) = \sum_{t=0}^{T-1} D_t(s).
\f]

One gradient step therefore costs one soft value iteration and one forward pass, about
\f$O(T\,|\mathcal{S}|\,|\mathcal{A}|\,b)\f$ where \f$b\f$ is the number of states an action can lead to.
For an infinite horizon, use the discounted soft Bellman equation
\f$Q(s, a) = R_w(s) + \gamma \sum_{s'} P(s' \mid s, a) V(s')\f$ until it converges, and discounted
visitation counts on both sides of the gradient.

The 2008 paper computes the backward pass with a partition-function recursion instead. For
deterministic dynamics the two agree. For stochastic dynamics that recursion lets the expert's
choices depend on how the randomness will turn out, which makes the model favour risky actions; the
causal version above does not.

Maximum-entropy IRL is the standard tabular method: the objective is concave for a linear reward, it
tolerates suboptimal demonstrations, and it gives both a reward and a stochastic policy. Its cost is
that it needs the dynamics \f$P\f$ and solves the environment at every gradient step, so it is limited
to environments small enough to solve.

## Deep maximum-entropy IRL

A linear reward can only weigh the features it is given. When the reward depends on the features in
a way a weighted sum cannot express, for example a cell is good only if it is near a blue object *and*
far from a red one, the linear model fails however many demonstrations there are. Wulfmeier, Ondruska
and Posner (2015) replace the weights with a neural network, \f$R_\theta(s) = f_\theta(\phi(s))\f$.

The backward and forward passes are unchanged. Only the gradient changes: the likelihood depends on
\f$\theta\f$ through the reward of each state, and its gradient with respect to the reward of state
\f$s\f$ is the difference in visits, so

\f[
\nabla_\theta L = \sum_{s \in \mathcal{S}} \bigl( \tilde D_E(s) - D(s) \bigr)\, \nabla_\theta R_\theta(s),
\f]

where \f$\tilde D_E(s)\f$ counts the expert's visits to \f$s\f$ per demonstration. In practice the
visit difference is handed to automatic differentiation as the gradient of the vector of rewards, and
one backward pass through the network does the rest. The objective is no longer concave, so the
result depends on the initial weights and on regularisation such as weight decay.

## Adversarial imitation and adversarial IRL

The methods above solve the environment at every step, which rules out large or continuous problems.
Adversarial methods sample the environment instead, with any policy-gradient learner such as PPO.

### GAIL

Ho and Ermon (2016) show that IRL followed by RL comes down to matching the expert's *occupancy
measure*, how often the policy takes each action in each state,
\f$\rho_\pi(s, a) = \sum_t \gamma^t P(s_t = s, a_t = a \mid \pi)\f$. With a particular regulariser on
the reward the matching becomes a game, as in a generative adversarial network. A classifier
\f$D(s, a)\f$, the *discriminator*, learns to tell the expert's state-action pairs from the policy's:

\f[
\max_{D}\;
\mathbb{E}_{\pi_E}\bigl[\log D(s, a)\bigr] + \mathbb{E}_{\pi}\bigl[\log\bigl(1 - D(s, a)\bigr)\bigr],
\f]

and the policy is trained by RL to fool it, with the reward \f$r(s, a) = -\log\bigl(1 - D(s, a)\bigr)\f$
and an entropy bonus. Training alternates between a few discriminator steps on fresh rollouts and
one policy update. The original paper used TRPO; PPO works as well.

GAIL needs no dynamics and handles continuous states and actions, and it is far less prone than
behaviour cloning to compounding errors, because the policy is trained on its own states. But it
recovers a policy, not a reward: once the policy matches the expert the discriminator outputs
\f$\tfrac12\f$ everywhere and carries no information.

### AIRL

Fu, Luo and Levine (2018) give the discriminator a structure that makes it hold a reward. With the
policy's own probability \f$\pi(a \mid s)\f$,

\f[
D(s, a, s') = \frac{\exp f(s, a, s')}{\exp f(s, a, s') + \pi(a \mid s)},
\qquad
f(s, a, s') = g(s) + \gamma\, h(s') - h(s).
\f]

The policy's reward is
\f$\log D - \log(1 - D) = f(s, a, s') - \log \pi(a \mid s)\f$, which is entropy-regularised RL on
\f$f\f$. The term \f$g\f$ approximates the reward, and \f$h\f$ is a learned shaping term that absorbs the
part of \f$f\f$ that comes from shaping. When \f$g\f$ depends only on the state and the dynamics are
deterministic (and meet a mild condition the paper calls decomposability), at the optimum \f$g\f$ equals the true reward up to a constant and \f$h\f$ equals the
optimal value function up to a constant. Because \f$g\f$ is free of shaping, which depends on the
dynamics, it can be optimised again after the dynamics change. That is the transfer that GAIL's
discriminator cannot give.

Fu et al. show it by learning in one environment and training a fresh policy on the recovered reward
in another: a maze whose wall moves, so that the way round it changes, and a four-legged robot whose
front legs no longer work. A policy trained on GAIL's discriminator, or on an AIRL reward that also
reads the action, fails after the change; one trained on AIRL's \f$g(s)\f$ adapts. Where the
dynamics are known, the cleanest test of this is to plan on the recovered reward in the changed
environment and measure the expected value difference there.

Since \f$h\f$ becomes the value, it must see every part of the state the value depends on, even
when \f$g\f$ needs less. A robot's reward may depend only on its position, but its value depends on
its heading too, because turning takes steps.

Guided cost learning (Finn, Levine and Abbeel, 2016) is the sampling form of maximum-entropy IRL that
AIRL grew from, and Finn, Christiano, Abbeel and Levine (2016) show how it relates to generative
adversarial networks.

## Learning from preferences

The methods above learn from an expert's demonstrations and can at best match the expert. Often
there is no expert to copy, only someone who can tell which of two pieces of behaviour is better, or
demonstrations of mixed quality that can be ranked. Learning from preferences learns a reward from
such comparisons. Its model is that of Bradley and Terry (1952): the probability that trajectory
\f$\tau^1\f$ is preferred to \f$\tau^2\f$ grows with the difference between their returns under the
reward \f$R_\theta\f$,

\f[
P(\tau^1 \succ \tau^2)
= \frac{\exp \sum_{s \in \tau^1} R_\theta(s)}
       {\exp \sum_{s \in \tau^1} R_\theta(s) + \exp \sum_{s \in \tau^2} R_\theta(s)},
\f]

and \f$\theta\f$ is fitted by minimising the cross-entropy between that probability and the labels,
\f$y = 1\f$ when \f$\tau^1\f$ was preferred, \f$y = 0\f$ when \f$\tau^2\f$ was and \f$\tfrac12\f$ for a tie:

\f[
L(\theta) = -\sum_{(\tau^1, \tau^2, y)} \Bigl[ y \log P(\tau^1 \succ \tau^2)
+ (1 - y) \log P(\tau^2 \succ \tau^1) \Bigr].
\f]

This is logistic regression on the difference of two returns. It needs no dynamics and no optimal
behaviour, only labels, and it fixes the scale of the reward that IRL leaves open: the reward is as
large as the labels are consistent. A constant added to the reward cancels between two trajectories
of the same length, which is why comparisons are usually made between segments of equal length; in
a task that ends, that leaves free the one number that says whether ending is good, and a segment
that stops where its episode ended is what teaches it.

There are two ways to get the comparisons:

- **While the policy learns.** Christiano et al. (2017) train a policy by RL on \f$R_\theta\f$, show a
  person pairs of short segments of its own rollouts, add the answers to the data and fit
  \f$R_\theta\f$ again, in a loop. The comparisons follow the policy, so they cover the states it
  reaches. An ensemble of reward models chooses the pairs it disagrees on most, and the reward is
  normalised before RL sees it. The reward model of RL from human feedback for language models
  (Ouyang et al., 2022) is trained the same way.
- **From ranked demonstrations.** T-REX (Brown, Goo, Nagarajan and Niekum, 2019) takes demonstrations
  ranked from worst to best, draws pairs of segments from them, the segment of the better
  demonstration labelled as preferred, and fits \f$R_\theta\f$ once, offline. The reward says what
  improves from one demonstration to the next, so a policy trained on it can do better than the best
  demonstration. D-REX (Brown, Goo and Niekum, 2019) makes the ranking itself: it clones the
  demonstrations and adds more and more noise to the clone's actions, and ranks the noisier rollouts
  lower.

Labels are cheap in a benchmark: a synthetic labeller compares the true returns of the two segments,
which also measures how many labels a method needs.

## Measuring a recovered reward

Comparing a recovered reward with the true one number by number is misleading, because of scaling and
shaping: two rewards can differ everywhere and still give the same behaviour. What matters is how well
an agent does when it optimises the recovered reward, judged by the true one. The standard measure is
the *expected value difference* (Levine, Popović and Koltun, 2011):

\f[
\mathrm{EVD}(\hat R) = V^{\pi^*}_{R}(\rho_0) - V^{\hat\pi}_{R}(\rho_0),
\f]

where \f$\pi^*\f$ is optimal for the true reward \f$R\f$, \f$\hat\pi\f$ is optimal for the recovered
reward \f$\hat R\f$, and both are evaluated under \f$R\f$. It is zero when the recovered reward leads to
optimal behaviour, whatever its numbers look like. It needs the true reward, so it is a measure for
benchmarks where the demonstrations come from an expert with a known reward.

Three more checks are worth running:

- **Transfer.** Optimise the recovered reward in a changed environment, another map or other
  dynamics, and compute the EVD there. This is what a reward is for, and it is where a reward beats a
  cloned policy.
- **The same as the expert.** For methods that give only a policy, such as behaviour cloning and
  GAIL, compare the policy's return under the true reward with the expert's.
- **Distance between rewards.** When rewards do need comparing directly, the EPIC distance (Gleave et
  al., 2021) first removes shaping and scale, then compares what is left.

## Choosing a method

| Situation | Method |
| --------- | ------ |
| plenty of demonstrations covering the states that matter, no environment to practise in | behaviour cloning |
| small environment with known dynamics, reward linear in good features | maximum-entropy IRL; apprenticeship learning if only a policy is needed |
| as above, but the reward is a nonlinear function of the features | deep maximum-entropy IRL |
| large or continuous environment, a simulator, only a policy needed | GAIL |
| large or continuous environment, a simulator, and the reward must carry over to changed dynamics | AIRL |
| no expert to copy, but behaviour of mixed quality that can be ranked | T-REX, or D-REX if nobody ranks it |
| someone who can compare behaviour while the policy learns | learning from human preferences (Christiano et al.) |
| small environment with known dynamics and the expert's whole policy, to see which rewards explain it | linear programming IRL |

## In practice

- **Features decide the result.** No method recovers a reward its features cannot express. Scale the
  features to similar ranges, and include a constant feature only if the length of an episode should
  matter.
- **Demonstrations.** Their number matters less than how much of the space they cover. A handful of
  demonstrations from varied start states teaches more than many from the same one.
- **Horizon.** Maximum-entropy IRL compares counts over the horizon it is given. Match it to the length
  of the demonstrations, or use discounting on both sides of the gradient.
- **Starts.** Start the forward pass where the demonstrations started, \f$\rho_0\f$ estimated from
  them, as Ziebart et al. (2008) do, not from the environment's own start distribution. A draw of
  demonstrations that happened to start near the goal otherwise reaches it more often than any policy
  can, and no reward matches it.
- **A prior.** Even with the right starts, an optimal, deterministic expert's counts lie on the edge
  of what policies can reach, which a soft policy reaches only as the weights go to infinity: without
  a prior the objective has no maximum and the weights grow for ever. A Gaussian prior on the weights,
  an L2 penalty of about \f$1/m\f$ for \f$m\f$ demonstrations, gives it one. It makes the fit
  converge; it does not make the reward better, and on a flexible reward it can make it worse.
- **Episodes that end.** When an episode ends, at a goal or in a crash, the policy stops collecting
  reward. A learned reward that is positive everywhere makes the agent avoid ending episodes, and one
  that is negative everywhere makes it end them as soon as it can. This is easy to miss in adversarial
  methods, whose reward has a fixed sign. Kostrikov et al. (2019) fix it by treating the end of an
  episode as an absorbing state with a learned reward of its own. The expert must then say which of
  its demonstrations ended and which were only cut short.
- **Comparisons.** Compare segments short enough that one of them is clearly better. Between
  segments of the same length a constant in the reward cancels, so they leave its offset free; in a
  task without an end that does no harm, but in one that ends, at a goal or a fall, the offset
  decides whether ending is worth more than going on. Let a segment stop where its episode ended,
  so that the comparisons teach the offset too, and when normalising the reward for RL, scale it
  but do not centre it.
- **The discriminator.** A discriminator that learns too fast gives the policy rewards that barely
  change. Take few discriminator steps per policy update, and use a gradient penalty or label
  smoothing.
- **Seeds.** Adversarial methods vary more from seed to seed than tabular ones. Report results over
  several seeds.

## In bitrl {#bitrl_irl_in_bitrl}

bitrl implements the methods of this guide in `bitrl/rl/irl/` and `bitrl/envs/irl/`, each with a
documented example. The examples build on each other, and each states what its method got right
and what it did not.

1. **Foundations.** \ref bitrl::rl::irl::Demonstrations "Demonstrations", recorded from any policy
   with \ref bitrl::rl::irl::record_demonstrations "record_demonstrations" and saved and loaded as
   CSV; \ref bitrl::rl::irl::LinearReward "LinearReward" and the
   \ref bitrl::rl::irl::feature_expectations "feature_expectations" of demonstrations;
   \ref bitrl::envs::irl::LearnedReward "LearnedReward", which replaces an environment's reward with
   a learned one; and \ref bitrl::envs::irl::FeatureGridWorld "FeatureGridWorld", a grid of terrain
   with known dynamics and a reward made of the features of its cells. Example:
   \ref bitrl_example_expert_demonstrations.
2. **Behaviour cloning**, with a table,
   \ref bitrl::rl::irl::TabularBehaviourCloning "TabularBehaviourCloning", and with a network,
   \ref bitrl::rl::irl::BehaviourCloning "BehaviourCloning", and the expert's labels for DAgger,
   \ref bitrl::rl::irl::record_expert_labels "record_expert_labels". Example:
   \ref bitrl_example_behaviour_cloning, on the grid and on CartPole: the clone does well where the
   expert went and poorly from starts it never saw, and DAgger closes the gap.
3. **Linear programming IRL**, \ref bitrl::rl::irl::LinearProgrammingIRL "LinearProgrammingIRL",
   with a reward a state or a reward made of features, solved by
   \ref bitrl::maths::optim::solve_linear_program "solve_linear_program", a simplex method: bitsim's
   ADMM solver was too inexact to tell which rewards the penalty makes zero. Example:
   \ref bitrl_example_linear_programming_irl. Without the penalty, the reward explains the expert's
   action uniquely in 60 of 79 cells, and its best policy loses more than a reward of the goal alone;
   just below the penalty at which the reward vanishes it has 45 nonzero cells and loses 0.022. With
   the four features it loses 0.016 on its grid and 0.015 on a new one, with the expert's whole
   policy rather than demonstrations.
4. **Apprenticeship learning** by the projection method,
   \ref bitrl::rl::irl::ApprenticeshipLearning "ApprenticeshipLearning", which solves each reward with
   \ref bitrl::rl::algos::dp::ValueIteration "ValueIteration" and computes the feature expectations of
   a policy exactly with \ref bitrl::rl::irl::expected_visits "expected_visits". Example:
   \ref bitrl_example_apprenticeship_learning, which finds a policy within about 0.12 of the
   expert's return, from the expert's starts and from starts it never used, with weights that are
   not the reward.
5. **Maximum-entropy IRL**, \ref bitrl::rl::irl::MaxEntIRL "MaxEntIRL", in its causal and discounted
   form, with \ref bitrl::rl::irl::soft_value_iteration "soft_value_iteration", and the expected
   value difference, \ref bitrl::rl::irl::expected_value_difference "expected_value_difference".
   Example: \ref bitrl_example_max_entropy_irl. The reward it recovers is almost as good as the
   true one on its own grid, and transfers poorly to a new grid, because the demonstrations never
   show the expert choosing between grass and water. From the demonstrations' starts,
   \ref bitrl::rl::irl::start_distribution "start_distribution", and with a standard normal prior,
   `l2` in \ref bitrl::rl::irl::MaxEntIRLConfig "MaxEntIRLConfig", the fit converges, to about the
   same reward.
6. **Deep maximum-entropy IRL**, \ref bitrl::rl::irl::DeepMaxEntIRL "DeepMaxEntIRL", with a reward
   network in libtorch. Example: \ref bitrl_example_deep_max_entropy_irl, on a grid with marshes,
   whose reward no weighted sum of the features can express: the network's reward transfers with
   half the loss of a linear one. A prior on the rewards, `reward_l2` in
   \ref bitrl::rl::irl::DeepMaxEntIRLConfig "DeepMaxEntIRLConfig", makes the fit converge, but
   the network's reward then transfers worse, with twice the loss.
7. **GAIL**, \ref bitrl::rl::irl::GAILDiscriminator "GAILDiscriminator" and
   \ref bitrl::rl::irl::GAILReward "GAILReward", with bitrl's PPO as the learner, unchanged. Example:
   \ref bitrl_example_gail_cartpole. From one demonstration, GAIL learns CartPole faster than PPO on
   the true reward, helped by its always-positive reward; with the logit of the discriminator as the
   reward, which can be negative, the policy learns to drop the pole. The discriminator can also
   learn the absorbing state of Kostrikov et al. (2019), with `absorbing` in
   \ref bitrl::rl::irl::GAILDiscriminatorConfig "GAILDiscriminatorConfig". On the logit it helps, but
   late and only partly: the policy still drops the pole for 400 episodes, then keeps it up for about
   87 steps of 500.
8. **AIRL**, \ref bitrl::rl::irl::AIRLDiscriminator "AIRLDiscriminator" and
   \ref bitrl::rl::irl::AIRLReward "AIRLReward", which recovers a reward of the state. Example:
   \ref bitrl_example_airl_warehouse, the reward of the warehouse robot
   (\ref bitrl::envs::pomdp::WarehouseRobot "WarehouseRobot") recovered from the demonstrations of a
   scripted controller, and fresh PPO agents trained on it. AIRL's own policy reaches the goal from
   62 starts in 100. The shaping \f$h\f$ learns the expert's value, and a PPO agent trained on
   \f$g\f$ with that shaping reaches the goal from 45. On \f$g\f$ alone, like on the warehouse's
   reward without its shaping, PPO never reaches it: the reward is too sparse. The example's
   discriminator lets \f$g\f$ and \f$h\f$ read different parts of the state. Example:
   \ref bitrl_example_airl_transfer, Fu et al.'s moved wall on the grid, with the walls of
   \ref bitrl::envs::irl::FeatureGridWorld "FeatureGridWorld": planned on in the maze with its gap
   moved, \f$g\f$'s best policy loses 0.18, where the expert's own policy, taken over as it is,
   loses 1.43. Maximum-entropy IRL on the same demonstrations does exactly as well: with the
   dynamics known, AIRL has no edge.
9. **Learning from preferences**, \ref bitrl::rl::irl::PreferenceReward "PreferenceReward", the
   Bradley-Terry model, with \ref bitrl::rl::irl::ranked_pairs "ranked_pairs" for T-REX,
   \ref bitrl::rl::irl::noisy_demonstrations "noisy_demonstrations" for D-REX, and
   \ref bitrl::rl::irl::PreferenceEnsemble "PreferenceEnsemble" to choose the comparisons to ask
   about. Segments are cut where their episode ends, so that the comparisons can say whether ending
   is worth more than going on. Examples: \ref bitrl_example_ranked_demonstrations, where D-REX's
   reward does far better than every demonstration it learned from, losing 0.026 against the best
   demonstrator's 0.51, and T-REX's makes road positive, so its best policy never reaches the goal;
   and \ref bitrl_example_preferences_cartpole, where PPO learns from 1200 comparisons of a labeller
   who wants the cart near the centre, and keeps it there nearly as well as PPO on the labeller's
   hidden reward itself.

## References

- P. Abbeel and A. Y. Ng. *Apprenticeship learning via inverse reinforcement learning.* ICML, 2004.
- S. Arora and P. Doshi. *A survey of inverse reinforcement learning: challenges, methods and
  progress.* Artificial Intelligence 297, 2021.
- R. A. Bradley and M. E. Terry. *Rank analysis of incomplete block designs: I. The method of paired
  comparisons.* Biometrika 39, 1952.
- D. S. Brown, W. Goo, P. Nagarajan and S. Niekum. *Extrapolating beyond suboptimal demonstrations via
  inverse reinforcement learning from observations.* ICML, 2019.
- D. S. Brown, W. Goo and S. Niekum. *Better-than-demonstrator imitation learning via
  automatically-ranked demonstrations.* CoRL, 2019.
- P. F. Christiano, J. Leike, T. B. Brown, M. Martic, S. Legg and D. Amodei. *Deep reinforcement
  learning from human preferences.* NeurIPS, 2017.
- C. Finn, P. Christiano, P. Abbeel and S. Levine. *A connection between generative adversarial
  networks, inverse reinforcement learning, and energy-based models.* NeurIPS workshop on adversarial
  training, 2016.
- C. Finn, S. Levine and P. Abbeel. *Guided cost learning: deep inverse optimal control via policy
  optimization.* ICML, 2016.
- J. Fu, K. Luo and S. Levine. *Learning robust rewards with adversarial inverse reinforcement
  learning.* ICLR, 2018.
- A. Gleave, M. Dennis, S. Legg, S. Russell and J. Leike. *Quantifying differences in reward
  functions.* ICLR, 2021.
- J. Ho and S. Ermon. *Generative adversarial imitation learning.* NeurIPS, 2016.
- I. Kostrikov, K. K. Agrawal, D. Dwibedi, S. Levine and J. Tompson. *Discriminator-actor-critic:
  addressing sample inefficiency and reward bias in adversarial imitation learning.* ICLR, 2019.
- S. Levine, Z. Popović and V. Koltun. *Nonlinear inverse reinforcement learning with Gaussian
  processes.* NeurIPS, 2011.
- A. Y. Ng, D. Harada and S. Russell. *Policy invariance under reward transformations: theory and
  application to reward shaping.* ICML, 1999.
- A. Y. Ng and S. Russell. *Algorithms for inverse reinforcement learning.* ICML, 2000.
- L. Ouyang et al. *Training language models to follow instructions with human feedback.* NeurIPS,
  2022.
- D. A. Pomerleau. *ALVINN: an autonomous land vehicle in a neural network.* NeurIPS, 1989.
- N. Ratliff, J. A. Bagnell and M. Zinkevich. *Maximum margin planning.* ICML, 2006.
- S. Ross and J. A. Bagnell. *Efficient reductions for imitation learning.* AISTATS, 2010.
- S. Ross, G. Gordon and J. A. Bagnell. *A reduction of imitation learning and structured prediction
  to no-regret online learning.* AISTATS, 2011.
- S. Russell. *Learning agents for uncertain environments.* COLT, 1998.
- M. Wulfmeier, P. Ondruska and I. Posner. *Maximum entropy deep inverse reinforcement learning.*
  arXiv:1507.04888, 2015.
- B. D. Ziebart, A. Maas, J. A. Bagnell and A. K. Dey. *Maximum entropy inverse reinforcement
  learning.* AAAI, 2008.
- B. D. Ziebart, J. A. Bagnell and A. K. Dey. *Modeling interaction via the principle of maximum
  causal entropy.* ICML, 2010.
