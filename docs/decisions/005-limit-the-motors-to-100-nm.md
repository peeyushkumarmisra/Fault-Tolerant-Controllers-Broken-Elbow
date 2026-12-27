# 005: Every motor is limited to 100 N m

**Status:** Accepted, December 2026. Replaces the first limit of 50 N m.

## Context

The torque limit shapes every score, because it decides how fast the shoulder can pull link 2 back. I had to fix it before tuning.

My arm has links of 1.0 m and 0.8 m, with 0.5 kg at the elbow and 1.5 kg at the hand:

- Holding it straight out takes about 31 N m, or 45 N m with the hidden 0.75 kg load.
- Drawing the figure 8 with that load peaks at 49 to 56 N m.

## Decision

`max_torque_nm` is 100 for all four joints and all ten controllers. That is about double what the drawing needs. For comparison, Universal Robots rates its shoulder joints at 54 N m (UR3e), 150 N m (UR5e) and 330 N m (UR10e).

## Alternatives

- **Stay at 50 N m.** The figure 8 with the hidden load already needs that much, so nothing would be left for the rescue.
- **No limit.** Then I would compare huge torques that no motor of this size has. That is a separate experiment, see [009](009-keep-the-shake-out-of-the-comparison.md).

## Consequences

- I chose the limit from this arm's weight and length, without the data sheet of a real motor.
- The tuning only fits this limit. With more torque, some controllers get worse at the centre.
- Real arms usually have weaker motors towards the hand.
- Scores from before the change can't be compared with the final ones, so `evaluation/expected.yaml` stores the limit next to every expected score.
