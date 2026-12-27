# 004: The score is how far the hand strays from link 2's own line

**Status:** Accepted, December 2026. Replaces an earlier score with a safe circle.

## Context

When the elbow dies, the line that link 2 lies on is the only space that is surely empty. The safest way out is straight back along it.

My first score ignored everything inside a "safe circle" of 1 m around the arm's own shoulder. At the edge of the figure 8, that left out nearly the whole way back.

## Decision

The score is the hand's worst distance in cm from the straight line between elbow and hand at the snap, and 0 is perfect. I measure until the hand has slid back the full length of link 2 (0.8 m).

- Pushing the hand past its old position also counts.
- The elbow dies at three points: edge, crossing and centre. I compare the controllers on the average, with the best and worst beside it.
- If the hand never slides back the full length, I count the whole run and mark the result with a `*`.

## Alternatives

- **Keep the safe circle.** Easier, but it doesn't measure the idea of my project.
- **Score the whole link.** The elbow moves on a circle, so the link can't stay on a straight line and a perfect score would be impossible.
- **Score the whole run.** The arm has to fold away in the end, so every controller would get a bad score for that.

## Consequences

- The score says nothing about crashes. They have their own score, which must be read beside this one.
- A `*` result can look better than it is. Before tuning, MPC scored 62.4 cm at the edge because link 2 slid back only 17 cm and then hung there.
- Only the hand's worst moment counts. The rest of link 2 isn't scored, and a short slip costs the same as a long one.
- The edge gives about two thirds of the average, so it hides differences at the other two points.
