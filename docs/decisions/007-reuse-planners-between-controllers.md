# 007: Controllers that ask for the same thing share a planner

**Status:** Accepted, December 2026

## Context

After [006](006-plan-the-pull-at-the-snap.md), every controller except RL needs a planner. They don't all ask for the same thing: a PID follows a wanted angle, but computed torque asks for an acceleration.

## Decision

Controllers that ask for the same kind of thing share a planner, so five planners serve nine controllers:

| Planner | It plans | Used by |
|---|---|---|
| `smc/whip` | shoulder torques | SMC |
| `pid/planned_moves` | shoulder speeds, flown with the PID itself | PID |
| `lqr/planned_pull` | torques, by repeating LQR along the motion | LQR, H-infinity |
| `mpc/planned_slide.py` | torques and length of the whole slide | MPC |
| `computed_torque/planned_push` | shoulder accelerations | computed torque, adaptive, backstepping, neural network SMC |

Each controller has its own planner settings in `params.yaml`.

## Alternatives

- **One planner per controller.** Four more planners to write, test and tune. I also could not tell if a difference in score came from the planner or from the controller.
- **One planner for everyone.** It would ignore how each controller works.

## Consequences

- Sharing makes the controllers less independent. The four that share `planned_push` score almost the same: 43.1 to 43.2 cm.
- I also started later controllers from first guesses found for earlier ones.
- They still differ in what each one adds. Adaptive and neural network SMC plan with the hidden weight they have noticed. H-infinity expects the worst push, but that changes its average by only about 0.01 cm.
- After a change in a shared planner, I have to fly up to four controllers again.
