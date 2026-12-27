# 006: Plan the pull at the snap, instead of only tuning gains

**Status:** Accepted, December 2026

## Context

Tuning only the gains or costs hardly helped. Every controller followed the same smooth path for the shoulder after the snap, and the average stray at 100 N m stayed high:

PID 56.7 cm, MPC 59.9, backstepping 66.9, neural network SMC 66.9, computed torque 67.4, adaptive 68.5, LQR 69.7, H-infinity 69.7.

Computed torque followed that path almost exactly and still strayed 67.4 cm, so the problem was the path itself.

## Decision

The controller now plans its own pull at the moment of the snap, from the arm's real position and speed. It tries or improves many pulls on a flat two-link model, keeps the one with the smallest worst stray, and follows it with its own control law.

Nine controllers do this, while RL's network chooses the torque step by step. SMC finds no such pull at the edge, so there it uses a smooth pull with four tuned numbers.

## Alternatives

- **Only tune the gains.** I tested this for eight controllers (results above).
- **One better path for everyone.** The good pulls at the three points look very different, so I think one path would hardly suit them all. I did not test that.
- **Store one finished pull per snap point.** It would only fit an elbow that dies at exactly those three points.

## Consequences

- The ten averages are practically a tie: 43.0 to 43.2 cm for the nine, 43.4 for RL. The edge, at about 89 to 90 cm, is the best I found, and I can't prove that it is the minimum.
- My comparison now says more about planning and the arm than about the ten control laws.
- Planning takes much longer than one control step of 1 ms: mostly 3 to 47 ms, and up to 81 ms in the worst case I measured. The quick simulator waits for it, but a real arm would not. With a freeze of 20 ms, PID goes from 89.3 / 36.5 / 3.1 to 90.7 / 37.3 / 4.5 cm (edge / crossing / centre).
- Some places on the 8 stay weak. When the elbow dies at 0.88 of a loop, H-infinity finds no pull and hits the next arm. At 0.85, LQR and PID hit it.
- The planners start from first guesses that I tuned for these three points and 100 N m.
