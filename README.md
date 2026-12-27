# Ten Controllers, One Broken Elbow

> **Status:** ✅ Done, as a simulation study. All ten controllers are built, tuned and scored by the same rules. The scores come from the quick simulator in this repository.

**Goal:** Find out which of ten controllers saves a robot arm best when its elbow suddenly dies in the middle of a figure 8.

**Result:** nearly a tie. All ten stray 43.0 to 43.4 cm on average. Planning the rescue mattered far more than which controller did it.

![SMC draws a figure 8, the elbow dies at the centre, and link 2 is pulled back along its old line, straying at most 3.4 cm](media/demo.gif)

SMC in my quick simulator, with the rescue slowed down 8 times. The centre is the easiest of the three places where I let the elbow die.

## Problem

Robots that share a workspace can hurt each other when one of them fails. If an elbow dies in the middle of a move, the forearm drops onto whatever is below. The motors that still work have about a second to pull it clear.

## My approach

I put ten identical arms in a circle, one per controller. Each has two links and four joints: a base that turns, a shoulder, and a ball-and-socket elbow. Only the chosen arm moves.

1. **Draw.** The arm draws an upright figure 8 in the shared middle (fully actuated).
2. **Snap.** Both elbow motors die. The next arm's hand waits right below.
3. **Rescue.** Only the base and the shoulder can pull the dead forearm away (underactuated).

When the elbow dies, the forearm is lying on one exact line in space, and since it is there, nothing else can be. So the safest way out is straight back along that line, like pulling a sword back into its sheath.

How the code fits together: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md). Why I built it this way: [docs/decisions](docs/decisions).

## My results

I measure the stray: the farthest the end of link 2 gets from its old line, in cm, until it has slid back the full length of the link. 0 is perfect. I let the elbow die at three points: the edge of the 8, its crossing, and the centre of the circle of arms.

I limited every motor to 100 N m, the most realistic limit for this arm's mass and link lengths.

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

I read this as a tie: 0.4 cm is too little to call one controller better than another.

![Worst stray of all ten controllers: about 3 cm at the centre, 36 to 37 cm at the crossing and 89 to 90 cm at the edge](media/stray_by_snap.png)

### With a hidden weight on the hand

Here the controllers do differ. The hand carries 0.75 kg, and no controller is told about it. This test isn't part of the score.

| Controller | Average stray (cm) |
|---|---|
| RL | 44.4 |
| Adaptive, neural network SMC | 44.6 |
| SMC | 48.0 |
| MPC | 49.7 |
| LQR, H-infinity | 53.8 |
| PID, backstepping | 55.7 |
| Computed torque | 56.7 |

It isn't a level field: RL, adaptive and neural network SMC were built with a hidden weight in mind, and most of the others weren't.

![Average stray with 0 to 1.5 kg of hidden weight: SMC rises to 55.3 cm, adaptive to 49.0, neural network SMC to 46.8 and RL to 46.0](media/hidden_weight.png)

### With the motor limit removed

More torque doesn't save them. I raised the limit step by step, looking for an average under 0.5 cm, and none of the ten gets there. Most gain little or nothing, because their plans are tuned for 100 N m.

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

The last column is a separate experiment that is not in this code. A very fast shoulder shake, planned beforehand on a flat arm, does get under 0.5 cm at all three points, and the column shows the smallest torque I found for it.

No real arm can do that. It also needs a control loop of about 16 kHz or faster and joint speeds of 21 rad/s or more, where the limit is 10. Don't compare these torques between controllers: the later ones got a better search ([why](docs/decisions/009-keep-the-shake-out-of-the-comparison.md)).

</details>

## Conclusion

The choice of controller barely mattered, and planning the rescue did.

For eight of the controllers I first tuned only the gains or costs, and that gave 57 to 70 cm. Adding a planned pull brought them to about 43 cm. All ten ended at 43.0 to 43.4 cm: about 3 cm at the centre, 37 cm at the crossing and 90 cm at the edge.

I think the arm and its motor torque set this limit, and the control law has little say in it. I can't prove that 43 cm is the minimum. It's the best I found.

The hidden 0.75 kg did separate them. The three that can notice it or have practised with it (adaptive, neural network SMC and RL) stayed within 1.5 cm of their normal score, while the others lost 5 to 14 cm.

## Good to know

My quick simulator waits while a controller plans at the snap. A real arm would not. With a 30 ms freeze, SMC's strays go from 89.4 / 36.4 / 3.4 to 90.7 / 37.4 / 4.9 cm.

## How I score

Why 100 N m? Holding the arm straight out takes 31 N m, or 45 N m with the hidden load. Drawing the figure 8 with that load peaks at 49 to 56 N m, so 100 leaves about double.

To keep it fair, every controller gets the same arm, the same figure 8, the same torque limit, the same gate and the same three snap points. I compare retracing on the average of the three rescues. For the other rescue scores I show the worst, because one bad rescue is one broken arm.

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

## Where things are

| Folder | What is inside |
|---|---|
| `params.yaml` | Every number. Gains are under `tunable`, the rest under `fixed` |
| `controllers/<name>/` | Everything about one controller: code, planner, trained networks, tests |
| `controllers/shared/` | What all controllers use: the arm's equations, the rescue path, the ROS 2 nodes |
| `arena/` | Arm model, Gazebo world, figure 8, gate, referee, quick simulator |
| `evaluation/` | Scores, retrace benchmark, scoreboard, tuning bench |
| `docs/` | Architecture and decision records |
| `media/` | The animation and charts on this page |

## Tech stack

Ubuntu 24.04 (Docker) · ROS 2 Jazzy · Gazebo Harmonic · Pinocchio · CasADi · PyTorch · Stable-Baselines3 · C++17 · Python 3.12

## How to run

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

## Roadmap

All ten steps are done.

<details>
<summary>The steps</summary>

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

## License

[MIT](LICENSE)
