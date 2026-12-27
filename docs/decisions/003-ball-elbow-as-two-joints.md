# 003: The ball-and-socket elbow is two joints at one point

**Status:** Accepted, December 2026

## Context

My arm has a ball-and-socket elbow, but Gazebo can't drive a single ball joint with motors. I also wanted the 3D arm, when it moves in one plane, to match the report behind this project, which only describes a flat arm with two links.

## Decision

The elbow is two hinges at exactly the same point: one bends link 2 up and down, the other left and right. With the turning base and the shoulder, the arm has four joints and four motors. When the elbow dies, both elbow motors die together.

## Alternatives

- **A real ball joint.** The closest to the idea, but without motors in Gazebo the arm could not draw the figure 8.
- **One plain hinge.** This is the report's flat arm, where link 2 can never swing sideways.
- **Three hinges at one point.** The third would only twist link 2 around its own length, which doesn't change the score.

## Consequences

- In one plane my model matches the report's equations. A test checks this at 20 random poses and speeds.
- My scores hardly test the sideways half, because the figure 8 stands upright in the arm's own plane. The planners use a flat arm, which is only exact while the base and the sideways joint stand still.
- The sideways joint stops at 85 degrees. At 90 degrees, the up-and-down hinge could no longer move the hand.
- With the shoulder straight up, the base can't control the sideways swing at all. LQR and H-infinity only get a solution because their model has a little joint friction.
