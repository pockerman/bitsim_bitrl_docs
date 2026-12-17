\page bitrl_alphazero_guide AlphaZero

AlphaZero learns to play a two-player board game from its rules alone. It has a neural network that,
given a position, suggests moves and estimates who will win, and a tree search that uses the network
to look ahead. The two improve each other: the search plays better than the network alone, so the
network is trained to predict what the search chose and how the game ended, and a better network makes
the next search better again. All its games are against itself. Silver et al. (2017) did this for Go as
AlphaGo Zero, and Silver et al. (2018) for chess, shogi and Go with the same method, as AlphaZero.

This page covers the games AlphaZero plays, the tree search it builds on, how the network changes that
search, how self-play produces training data, and how to measure the result. Small games, Connect2 and
tic-tac-toe, are enough to see every part at work, and they can be solved exactly, which gives a perfect
player to compare against. \ref bitrl_alphazero_in_bitrl "The last section" lists what bitrl has.

## Two-player games

AlphaZero plays games that are

- **two-player and zero-sum**: what one player wins the other loses. The outcome of a game is
  \f$z = +1\f$ for a win, \f$-1\f$ for a loss and \f$0\f$ for a draw;
- **of perfect information**: both players see the whole position, with no cards held back and no dice;
- **deterministic and turn-based**: a move leads to one position, and the players take turns;
- **known**: the rules can be simulated, so the search can try a move without playing it.

Go, chess, Connect Four and tic-tac-toe are such games. Poker is not (hidden cards), nor backgammon
(dice).

### Seen from the player to move {#bitrl_alphazero_canonical}

Code for such games becomes much simpler if every position is described from the point of view of the
player whose turn it is: "my stones" and "the opponent's stones" rather than "black" and "white". A
value \f$v(s)\f$ is then the outcome expected by the player to move in \f$s\f$. Since the game is zero-sum,
the value of the position after a move, seen by the opponent who now moves, is the negative of the
value for the player who made it. This is the negamax form of minimax:

\f[
v(s) = \max_{a} \bigl(-v(s')\bigr), \qquad s' = \text{the position after playing } a \text{ in } s,
\f]

with \f$v(s) = z\f$ for the player to move when the game is over. A single network then serves both
players, and every value in a search is negated once per ply on the way back up the tree.

### Solving a game exactly

Minimax with this recursion finds the value of every position and an optimal move in each. Its cost
grows with the number of positions, so it is hopeless for chess or Go but easy for small games:

- **Connect2** has four cells in a row. The players take turns to put a stone in an empty cell, and the
  first with two stones side by side wins. The first player wins by starting in one of the two middle
  cells: the opponent cannot block both neighbours.
- **Tic-tac-toe** has 5,478 legal positions, 765 if positions that are rotations or reflections of
  each other are counted once. With perfect play on both sides it is a draw.

For such games the exact solution is the yardstick: a learned player is perfect if it never loses
against minimax and always wins the positions minimax says are won. It is also possible to check every
position, not just the ones a few games reach.

## Monte Carlo tree search

Monte Carlo tree search (MCTS; Coulom, 2006; Kocsis and Szepesvári, 2006; see Browne et al., 2012, for a
survey) builds a tree of positions from the current one, one path per *simulation*. Every node keeps,
for each move \f$a\f$, a visit count \f$N(s, a)\f$ and a total value \f$W(s, a)\f$, whose ratio
\f$Q(s, a) = W(s, a) / N(s, a)\f$ is the mean outcome of that move so far. One simulation has four steps:

1. **Selection.** From the root, choose moves by a rule that balances moves that have done well with
   moves that have been tried little, until a position that is not yet in the tree.
2. **Expansion.** Add that position to the tree.
3. **Evaluation.** Estimate its value. Plain MCTS plays the game to the end with random moves, a
   *rollout*, and takes the outcome.
4. **Backup.** Add the value to \f$W\f$ and one to \f$N\f$ along the path, negating the value at each
   ply so that each node sees it from the side of the player to move there.

After the simulations, the move played is the one visited most at the root. UCT, the usual selection
rule, adds an exploration bonus from the UCB1 bandit algorithm:

\f[
a = \arg\max_a \; Q(s, a) + c \sqrt{\frac{\ln N(s)}{N(s, a)}}, \qquad N(s) = \sum_b N(s, b),
\f]

and tries every move once before using it. bitrl's MCTS, in \ref bitrl_example_mcts_line_following,
is of this kind.

Random rollouts are cheap and know nothing about the game. In a game where random play says little
about who is winning, as in Go or chess, they give poor values, and every move must be tried at least
once, so a search with many legal moves spreads its simulations thinly.

## The search in AlphaZero

AlphaZero replaces both weaknesses with one network \f$f_\theta\f$ that, for a position \f$s\f$, returns

- a **policy** \f$p = (p_a)\f$, a probability for each legal move, the network's guess of the move the
  search will prefer; and
- a **value** \f$v \in [-1, 1]\f$, its guess of the outcome for the player to move.

The value replaces the rollout: a new leaf is evaluated by the network, once. The policy becomes a
*prior* \f$P(s, a) = p_a\f$ stored on the node when it is expanded, and selection uses the PUCT rule
(after Rosin, 2011):

\f[
a = \arg\max_a \; Q(s, a) + c_{\text{puct}}\, P(s, a)\, \frac{\sqrt{N(s)}}{1 + N(s, a)}.
\f]

A move with a high prior is explored first; as its visits grow, its bonus shrinks and its mean value
\f$Q\f$ takes over. A move the network gives almost no probability is still tried, but only once the
others' bonuses have shrunk below its own. \f$Q\f$ of a move never tried is usually taken as 0, a draw,
or as the parent's value. Silver et al. (2018) let \f$c_{\text{puct}}\f$ grow slowly with \f$N(s)\f$,
from 1.25; a constant between 1 and 2 works for small games.

A simulation is then: select with PUCT down to a leaf; if the game is over there, its value is the
outcome, otherwise expand the leaf with the network's \f$(p, v)\f$; back \f$v\f$ up the path, negating at
each ply. The number of simulations per move is the main lever on strength: 800 in AlphaZero, a few
dozen are enough for tic-tac-toe.

### Noise at the root

Self-play must keep trying moves that the network currently dislikes, or it will never find out that
they are good. AlphaZero mixes Dirichlet noise into the priors at the root, and only there:

\f[
P(s_{\text{root}}, a) = (1 - \varepsilon)\, p_a + \varepsilon\, \eta_a, \qquad \eta \sim \text{Dir}(\alpha),
\f]

with \f$\varepsilon = 0.25\f$, and \f$\alpha\f$ smaller when there are more legal moves: 0.3 for chess,
0.03 for Go. A common rule of thumb is \f$\alpha \approx 10 / n\f$ for \f$n\f$ typical legal moves, which is
about 1 for tic-tac-toe. The noise is for training games only, never for evaluation.

### From visits to a move

The search's result is the visit counts at the root, turned into a policy with a temperature
\f$\tau\f$:

\f[
\pi(a) = \frac{N(s, a)^{1/\tau}}{\sum_b N(s, b)^{1/\tau}}.
\f]

With \f$\tau = 1\f$ moves are drawn in proportion to their visits, which keeps self-play games varied;
as \f$\tau \to 0\f$ the most visited move is played. AlphaGo Zero used \f$\tau = 1\f$ for the first 30
moves of a training game and \f$\tau \to 0\f$ afterwards; in a game of nine moves at most, one or two moves
at \f$\tau = 1\f$ are enough. In evaluation \f$\tau \to 0\f$ throughout.

## The network

The input encodes the position from the side of the player to move, usually as planes: one for that
player's stones, one for the opponent's, and more for anything the rules need, such as castling rights
or repetitions in chess. A shared body, a residual convolutional network in AlphaZero and a small
fully connected one for a board of nine cells, feeds two heads:

- the **policy head** gives one logit for every move the game allows anywhere; illegal moves are
  masked out (their logits set to \f$-\infty\f$) before the softmax;
- the **value head** gives one number through \f$\tanh\f$.

From a self-play position \f$s\f$ with search policy \f$\pi\f$ and final outcome \f$z\f$ (from the side of the
player who moved in \f$s\f$), the loss is

\f[
\ell(\theta) = (z - v)^2 - \pi^\top \log p + c \lVert \theta \rVert^2,
\f]

a squared error for the value, a cross-entropy pulling the policy towards the search's, and weight
decay. The policy target is the *search's* policy, not the move played: the network learns to imitate a
stronger player, which is why AlphaZero is also called expert iteration (Anthony, Tian and Barber, 2017).

### Symmetries

A board with symmetries gives more data for free. A tic-tac-toe position has 8 equivalents under
rotation and reflection, with the same value and the same policy, moved accordingly. AlphaGo Zero used
Go's eight to augment its training data; AlphaZero did not, since chess and shogi have none. Connect2
has one: the mirror image of the row.

## Self-play and training

Training alternates three things, in sequence or in parallel:

1. **Self-play.** The current network plays games against itself, with a search for every move, root
   noise and the temperature schedule. Each position is stored with its \f$\pi\f$; when the game ends,
   each is labelled with \f$z\f$ from the side of the player who moved there.
2. **Training.** The network is trained on minibatches drawn from a buffer of the most recent games:
   old games come from a weaker player, and keeping them too long teaches stale targets.
3. **Evaluation.** AlphaGo Zero let a new network replace the one generating games only if it won at
   least 55% of 400 games against it. AlphaZero dropped this gate and always used the latest network.
   The gate guards against a bad update but slows training; in small games either works, and the gate
   makes a run easier to follow.

The value target \f$z\f$ is noisy: a position that is a draw with perfect play may be labelled a win
because the opponent blundered later. Many games average the noise out. Some implementations use the
root's \f$Q\f$ instead of \f$z\f$, or a mix of the two, which is less noisy but biased by the search.

## Measuring the result

- **Against fixed opponents.** Win, draw and loss rates against a random player and against the exact
  minimax player, playing both first and second. Against minimax in tic-tac-toe the best possible
  result is all draws.
- **Against every position.** In a small game, compare the network and the search with minimax in every
  legal position: the share of positions where the chosen move is optimal, and the error of \f$v\f$
  against the exact value. Self-play only visits the positions good play reaches; this shows whether the
  player also knows what to do after an opponent's odd move.
- **Network alone and with search.** The network's policy without any search measures what it has
  learned; the search on top shows how much look-ahead adds.
- **Over training.** These numbers against the training step, or the Elo rating of successive networks
  playing each other, show whether training still improves the player.

## Choosing a method

| Situation | Method |
| --------- | ------ |
| small game that can be searched to the end | minimax with alpha-beta pruning: exact, and needs no training |
| large game, no good way to score a position, a fixed time per move | MCTS with random rollouts |
| large game, a simulator of the rules, and time to train | AlphaZero |
| as above, but the rules cannot be simulated, only experienced | MuZero (Schrittwieser et al., 2020), which also learns a model of the game |

## In practice

- **Start small.** Connect2 shows within minutes whether the search, the signs and the targets are
  right: the network should learn to start in a middle cell and to block or win at once. Most bugs are
  a sign that is not flipped at the right ply.
- **Check the search alone.** With a uniform prior and rollouts in place of the network, the search is
  plain MCTS, which already plays tic-tac-toe well with a few hundred simulations. Test it against
  minimax before adding the network.
- **Simulations per move.** Too few and the search adds nothing over the network; too many and
  self-play is slow. Time spent in the search grows linearly with them; start with a few dozen.
- **Exploration.** If self-play games all look alike, the network never sees the positions it plays
  badly. Raise \f$\alpha\f$ or \f$\varepsilon\f$, or play more moves at \f$\tau = 1\f$.
- **Draws.** In tic-tac-toe good players always draw, so the value targets become mostly zero as the
  player improves. That is the right answer, but check a few won positions to see that the value has
  not collapsed to zero everywhere.
- **The buffer.** Keep the last few training rounds of games; train for a few passes over it each round,
  not until the loss stops falling, or the network fits the noise in \f$z\f$.
- **Seeds.** Self-play is random. Report results over several seeds.

## In bitrl {#bitrl_alphazero_in_bitrl}

bitrl implements AlphaZero in `bitrl/envs/board_games/` and `bitrl/rl/games/`, in three steps, each
with a documented example in the "Board games" section of the examples. The examples build on each
other, and each states what worked and what did not.

1. **Two-player games.** \ref bitrl::envs::board_games::two_player_game "two_player_game", the
   interface of a game seen from the player to move: its legal moves, `play()`, whether it is over,
   its outcome for the player to move, and a key for every position.
   \ref bitrl::envs::board_games::MNKGame "MNKGame" is the m,n,k-game, with
   \ref bitrl::envs::board_games::TicTacToe "TicTacToe" and
   \ref bitrl::envs::board_games::Connect2Game "Connect2Game", which has the rules of
   \ref bitrl::envs::connect2::Connect2 "Connect2". \ref bitrl::rl::games::Minimax "Minimax" solves
   them exactly, and \ref bitrl::rl::games::MinimaxPlayer "MinimaxPlayer",
   \ref bitrl::rl::games::RandomPlayer "RandomPlayer" and
   \ref bitrl::rl::games::play_match "play_match" play them. Example:
   \ref bitrl_example_minimax_games, where Connect2 is a win for the first player, who starts in the
   middle, tic-tac-toe is a draw with 4,520 positions where the game goes on, and the perfect player
   never loses.
2. **PUCT search.** \ref bitrl::rl::games::PUCTSearch "PUCTSearch", with root noise, and
   \ref bitrl::rl::games::visit_policy "visit_policy" for the temperature, takes its priors and values
   from any \ref bitrl::rl::games::game_evaluator "game_evaluator";
   \ref bitrl::rl::games::RolloutEvaluator "RolloutEvaluator", uniform priors and random rollouts,
   makes it plain MCTS. Example: \ref bitrl_example_mcts_tic_tac_toe, from 2 to 1600 simulations a
   move. Plain MCTS plays an optimal move in nearly every position at 1600 but still loses 5 games in
   100 as the second player against minimax, while exact values play perfectly from 10 simulations.
3. **AlphaZero.** \ref bitrl::rl::games::AlphaZero "AlphaZero", with a policy and value network in
   libtorch, \ref bitrl::rl::games::PolicyValueNetImpl "PolicyValueNet",
   \ref bitrl::rl::games::NetworkEvaluator "NetworkEvaluator" to search with it, self-play, a buffer
   of recent positions and an optional gate. Its iterations run in bitrl's
   \ref bitrl::rl::RLSerialAgentTrainer "RLSerialAgentTrainer", with the game's start as the
   environment. Example: \ref bitrl_example_alphazero_games. Connect2 is learnt perfectly in 0.1 s
   of training. In 20 s of tic-tac-toe the network alone goes from 55% to 85% optimal moves, and with
   the search it never loses as the first player, but it still loses 20 games in 100 as the second
   player against minimax: its values are poor in the positions its own games do not reach, and the
   search with it is barely better than plain MCTS with the same simulations.

## References

- T. Anthony, Z. Tian and D. Barber. *Thinking fast and slow with deep learning and tree search.*
  NeurIPS, 2017.
- C. B. Browne, E. Powley, D. Whitehouse, S. M. Lucas, P. I. Cowling, P. Rohlfshagen, S. Tavener,
  D. Perez, S. Samothrakis and S. Colton. *A survey of Monte Carlo tree search methods.* IEEE
  Transactions on Computational Intelligence and AI in Games 4(1), 2012.
- R. Coulom. *Efficient selectivity and backup operators in Monte-Carlo tree search.* Computers and
  Games, 2006.
- L. Kocsis and C. Szepesvári. *Bandit based Monte-Carlo planning.* ECML, 2006.
- C. D. Rosin. *Multi-armed bandits with episode context.* Annals of Mathematics and Artificial
  Intelligence 61(3), 2011.
- J. Schrittwieser et al. *Mastering Atari, Go, chess and shogi by planning with a learned model.*
  Nature 588, 2020.
- D. Silver et al. *Mastering the game of Go without human knowledge.* Nature 550, 2017.
- D. Silver et al. *A general reinforcement learning algorithm that masters chess, shogi, and Go
  through self-play.* Science 362, 2018.
