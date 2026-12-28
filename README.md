# Ten Controllers, One Broken Elbow

When a robot arm's elbow dies in the middle of a move, the joints that still work have about a second to pull the forearm clear. I built ten controllers for that second and benchmarked them on the same arm, under the same rules. The finding: planning the recovery matters more than the controller that carries it out.

Built by Piyush Mishra. Building robots? [Message me on LinkedIn](https://www.linkedin.com/in/pkm29).

[![CI](https://github.com/peeyushkumarmisra/fault-tolerant-controllers-broken-elbow/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/peeyushkumarmisra/fault-tolerant-controllers-broken-elbow/actions/workflows/ci.yml) ![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-14452F) ![C++17](https://img.shields.io/badge/C%2B%2B-17-B5482A) ![Python 3.12](https://img.shields.io/badge/Python-3.12-14452F) ![PyTorch](https://img.shields.io/badge/PyTorch-RL-B5482A) [![MIT licence](https://img.shields.io/badge/licence-MIT-E9C46A)](LICENSE)

![SMC draws a figure 8, the elbow dies at the centre, and link 2 is pulled back along its old line, straying at most 3.4 cm](media/demo.gif)

*Sliding mode control in the fast simulator, with the recovery slowed down 8 times. The centre is the easiest of the three failure points.*

[Architecture](docs/ARCHITECTURE.md) · [Design decisions](docs/decisions) · [Run it](#run-it)

## The tripwire

The moment the elbow dies, the drawing stops and a recovery move takes over. It aims to pull the forearm back along the only path known to be free.

[![Tripwire 3 of 5. AI proposes, physics checks, robot acts, sensors report. This project asks: What if the elbow dies mid-move?](media/tripwire.png)](https://github.com/peeyushkumarmisra)

One of five projects that guard the same loop: [Packing](https://github.com/peeyushkumarmisra/Physics-Aware-VLM-Packing) · [VLA](https://github.com/peeyushkumarmisra/VLA-Visual-Haptics) · **Ten controllers** · [Navigation](https://github.com/peeyushkumarmisra/Autonomous-Navigation-Security) · [Dissertation](https://github.com/peeyushkumarmisra/Physics-Informed-Manipulator-IDS)

## Results

- **The plan matters more than the control law.** Tuning the gains alone left eight controllers at 57 to 70 cm of deviation. A pull planned at the moment of failure brought them to **about 43 cm**.
- **All ten finish within 0.4 cm of each other**, from PID to MPC to reinforcement learning.
- **A hidden 0.75 kg payload separates them.** Adaptive, neural network SMC and RL stay within 1.5 cm of their normal score. The others lose 5 to 14 cm.

Scores come from the fast simulator in this repository, which runs the same controller code as the Gazebo demo and flies one recovery in about a second.

![Worst stray of all ten controllers: about 3 cm at the centre, 36 to 37 cm at the crossing and 89 to 90 cm at the edge](media/stray_by_snap.png)

## The problem

Robots that share a workspace can hit each other when one of them fails. If an elbow dies mid-move, the forearm drops onto whatever is below it, and only the base and the shoulder can still act on it.

## How it works

Ten identical arms stand in a circle, one per controller. Each has two links and four joints: a turning base, a shoulder, and a ball-and-socket elbow.

1. **Draw.** The arm draws an upright figure 8 in the shared middle, fully actuated.
2. **Fail.** Both elbow motors die, at the edge of the 8, its crossing, or the centre of the circle.
3. **Plan.** The controller works out a pull from the arm's real position and speed. RL decides step by step instead.
4. **Recover.** The base and the shoulder pull the forearm back towards the line it was lying on, the only space known to be free.

A referee node owns the target, the moment of failure, the 100 N m torque limit and the log. A controller receives joint states and answers with torque, so every controller faces the same conditions.

## The benchmark

The main score is the stray: the farthest the end of link 2 gets from its old line, in cm, until it has slid back the full length of the link. Lower is better.

| Controller | Edge | Crossing | Centre | Average | Best | Worst |
|---|---|---|---|---|---|---|
| PID | 89.3 | 36.5 | 3.1 | **43.0** | 3.1 | 89.3 |
| MPC | 89.5 | 36.5 | 3.0 | **43.0** | 3.0 | 89.5 |
| SMC | 89.4 | 36.4 | 3.4 | **43.1** | 3.4 | 89.4 |
| Computed torque | 89.7 | 36.5 | 3.3 | **43.1** | 3.3 | 89.7 |
| H-infinity | 89.7 | 36.5 | 3.1 | **43.1** | 3.1 | 89.7 |
| LQR | 89.9 | 36.5 | 3.1 | **43.2** | 3.1 | 89.9 |
| Adaptive | 90.0 | 36.5 | 3.2 | **43.2** | 3.2 | 90.0 |
| Backstepping | 89.7 | 36.5 | 3.3 | **43.2** | 3.3 | 89.7 |
| Neural network SMC | 89.8 | 36.4 | 3.3 | **43.2** | 3.3 | 89.8 |
| RL | 89.9 | 37.0 | 3.3 | **43.4** | 3.3 | 89.9 |

A spread of 0.4 cm is too small to rank them, so I read this as a tie.

### With a hidden payload

The hand carries 0.75 kg, and no controller is told about it.

| Controller | Average stray (cm) |
|---|---|
| RL | 44.4 |
| Adaptive, neural network SMC | 44.6 |
| SMC | 48.0 |
| MPC | 49.7 |
| LQR, H-infinity | 53.8 |
| PID, backstepping | 55.7 |
| Computed torque | 56.7 |

RL, adaptive and neural network SMC were designed with an unknown payload in mind, most of the others were not, and here that pays off. This test is separate from the main score.

![Average stray with 0 to 1.5 kg of hidden weight: SMC rises to 55.3 cm, adaptive to 49.0, neural network SMC to 46.8 and RL to 46.0](media/hidden_weight.png)

### With the motor limit removed

More torque does not buy a better recovery. Raising the limit step by step takes the best average from 43.0 to 40.6 cm (MPC at 400 N m), and most controllers gain little or nothing.

<details>
<summary>The numbers, and a shake that does get under 0.5 cm</summary>

| Controller | Closest average (cm) | Motor limit for it (N m) | Under 0.5 cm? | Shake experiment (N m) |
|---|---|---|---|---|
| MPC | 40.6 | 400 | No | 482,965 |
| Backstepping | 42.5 | 200 | No | 455,188 |
| Computed torque | 42.6 | 200 | No | 459,281 |
| Adaptive | 42.6 | 200 | No | 458,224 |
| PID | 43.0 | 100 | No | 816,852 |
| SMC | 43.1 | 100 | No | 1,465,000 |
| H-infinity | 43.1* | 100 | No | 472,925 |
| LQR | 43.2 | 100 | No | 1,160,671 |
| Neural network SMC | 43.2 | 100 | No | 454,819 |
| RL | 43.4 | 100 | No | 453,790 |

\* 42.0 at 200 N m, but there the hand never slides back the full length at the edge.

The last column is a separate experiment, and its code is not in this repository. A very fast shoulder shake, planned beforehand on a flat arm, does get under 0.5 cm at all three points, and the column shows the smallest torque I found for it.

It is far outside what a physical arm can do: it also needs a control loop of about 16 kHz or faster and joint speeds of 21 rad/s or more, where the limit is 10. Don't compare these torques between controllers: the later ones got a better search ([why](docs/decisions/009-keep-the-shake-out-of-the-comparison.md)).

</details>

<details>
<summary>The ten scores in the scoreboard</summary>

| Score | Question | Better |
|---|---|---|
| Retrace (the main score) | How far does the end of link 2 stray from its old line? (cm) | Lower |
| Crash | Did the dead link hit the next arm? Yes or no | No |
| Closest pass | How much space was left between the two arms? (cm) | Higher |
| Safe after | How long until the hand stays within 1 m of its own shoulder? (s) | Lower |
| Sway at the end | How fast does the dead link still swing in the last 5 s? (rad/s) | Lower |
| Figure 8 error | How far is the hand from where it should be? (mm, root mean square) | Lower |
| Hidden weight | The same, with extra weight at the hand that the controller is not told about (mm) | Lower |
| Effort | How much torque did it use over time? (N²m²s) | Lower |
| Shaking | How much does the torque jump around? (N m per second) | Lower |
| Slowest compute | How long does one decision take at worst? (µs) | Lower |

</details>

## Engineering decisions

- **Fix the path before the gains.** Computed torque followed the first recovery path almost exactly and still strayed 67.4 cm. That showed the path was the problem, so nine controllers now plan their own pull and RL learns its own. ([006](docs/decisions/006-plan-the-pull-at-the-snap.md))
- **One simulator for tuning, one for the full ROS 2 chain.** The fast simulator calls the eight C++ controllers through a small C bridge, so nothing is written twice. ([002](docs/decisions/002-quick-simulator-shares-the-cpp-code.md))
- **A realistic torque limit.** Holding the arm straight out takes 31 N m, or 45 N m with the hidden load, and drawing the figure 8 with that load peaks at 49 to 56 N m. 100 N m leaves about double. ([005](docs/decisions/005-limit-the-motors-to-100-nm.md))
- **RL trained from zero.** It learned with PPO and never saw another controller's solution. Payloads from 0.6 to 0.9 kg were kept out of training, so the 0.75 kg test is fair. ([008](docs/decisions/008-train-rl-from-zero.md))

## Run it

Open the folder in VS Code and choose **Reopen in Container**. Then, inside the container, from the project folder:

```bash
# build, then open a new terminal so it finds the build
colcon build

# run all tests: 76 in C++, 151 in Python
colcon test && colcon test-result --verbose
pytest

# the results table above, for every controller or only some
python3 -m evaluation.retrace
python3 -m evaluation.retrace --controller smc pid

# one run without Gazebo, in about a second
python3 -m arena.quick_sim --controller smc --scenario elbow_failure --snap centre

# the same run in Gazebo
ros2 launch broken_elbow demo.launch.py controller:=smc scenario:=elbow_failure snap:=centre

# the strays of saved Gazebo runs beside the expected ones
python3 -m evaluation.check --controller smc
```

<details>
<summary>Tuning, the full scoreboard and training</summary>

```bash
# try new gains: old and new scores side by side, plus a plot. params.yaml stays as it is
python3 -m evaluation.tune --controller smc --set rescue_calm=20

# fly every controller and write the scoreboard with all scores
python3 -m evaluation.scoreboard --fly
```

I included the trained networks, so you only need to train again after changing the arm:

```bash
# RL's three networks: draw, rescue and calm (takes hours)
python3 -m controllers.rl.train_rl

# the network that chooses neural network SMC's pull (about 10 min)
python3 -m controllers.nn_smc.train_pull
```

</details>

<details>
<summary>Where things are</summary>

| Folder | What is inside |
|---|---|
| `params.yaml` | Every number. Gains are under `tunable`, the rest under `fixed` |
| `controllers/<name>/` | Everything about one controller: code, planner, trained networks, tests |
| `controllers/shared/` | What all controllers use: the arm's equations, the rescue path, the ROS 2 nodes |
| `arena/` | Arm model, Gazebo world, figure 8, gate, referee, quick simulator |
| `evaluation/` | Scores, retrace benchmark, scoreboard, tuning bench |
| `docs/` | Architecture and decision records |
| `media/` | The animation and charts on this page |

</details>

<details>
<summary>Build steps, all done</summary>


- [x] Step 1: Container
- [x] Step 2: Arm model (URDF)
- [x] Step 3: Arena: ten arms, figure 8, torque gate, elbow switch
- [x] Step 4: All ten controllers, not tuned
- [x] Step 5: Logging, scoreboard and tuning tools
- [x] Step 6: Retrace benchmark at 100 N m, tune SMC
- [x] Step 7: Tune PID, LQR, MPC and RL
- [x] Step 8: First comparison, five controllers
- [x] Step 9: Tune the other five
- [x] Step 10: Final comparison, all ten

</details>

## Scope

- **Simulators:** every score comes from the fast simulator in `arena/quick_sim.py`. Gazebo Harmonic runs the same controllers through the full ROS 2 chain, and `evaluation/check.py` compares the two.
- **Planning time:** the fast simulator waits while a controller plans, and a physical arm would not. With a 30 ms freeze, SMC's strays go from 89.4 / 36.4 / 3.4 to 90.7 / 37.4 / 4.9 cm (edge / crossing / centre).
- **Contact:** the fast simulator has no collisions, so crashes are worked out afterwards and scored separately. A few failure points between the three tested ones stay weak ([006](docs/decisions/006-plan-the-pull-at-the-snap.md)).
- **Best found:** 43 cm is the lowest average at 100 N m that I found. I have no proof that it is the minimum.
- **Tuning:** gains, plans and networks fit this arm and this torque limit.

## Built with

Ubuntu 24.04 (Docker) · ROS 2 Jazzy · Gazebo Harmonic · Pinocchio · CasADi · PyTorch · Stable-Baselines3 · C++17 · Python 3.12

## Licence

[MIT](LICENSE)
