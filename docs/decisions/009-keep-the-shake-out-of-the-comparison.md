# 009: The shoulder shake is reported, but kept out of the comparison

**Status:** Accepted, December 2026

## Context

Besides the score at 100 N m, I have a torque score: without the motor limit, the lowest torque that gets under 0.5 cm wins. None of the real controllers gets there. Most stay at 42 to 43 cm, and MPC gets closest, with 40.6 cm at 400 N m.

A fast shoulder shake, planned beforehand, does get under 0.5 cm, but only in separate test copies on a flat arm. It is not in this repository's code. The smallest torque I found for all three points, in the order of tuning:

SMC 1,465,000 N m, LQR 1,160,671, PID 816,852, MPC 482,965, computed torque 459,281, adaptive 458,224, H-infinity 472,925, backstepping 455,188, neural network SMC 454,819, RL 453,790.

## Decision

The torque score belongs to the real code, and there it decides nothing. I report the shake torques beside it as an experiment, and I place no controller above another because of them.

## Alternatives

- **Let the shake torques count.** The numbers fall almost exactly in the order of tuning. I started most searches from the plans of an earlier controller, so later ones got a better search.
- **Run the same search again for all ten.** Fair, but I did not do it.
- **Leave the shake out.** Then nobody would see how far away 0 cm really is.

## Consequences

- My results give no single best controller.
- The shake torques are the smallest ones I found. I have no proof that they are minimums.
- The shake is far from any real arm: control loops of about 16 to 160 kHz instead of 1 kHz, and joint speeds of 21 to 156 rad/s with a limit of 10.
- It has almost no margin. A start error of 0.0001 rad can already push it over 0.5 cm.
- For RL, I planned the shake separately. The network did not learn it.
