# 002: A quick simulator that runs the same C++ code

**Status:** Accepted, December 2026

## Context

Tuning ten controllers takes a very large number of flights, and in Gazebo each one means starting a world, ten arms and several nodes. A second simulator only helps me if it runs the real controllers.

## Decision

I tune in a quick simulator, `arena/quick_sim.py`, which flies one arm in about a second per run. Every score in this project comes from it.

- The arm's motion comes from Pinocchio in steps of 1 ms, from the same URDF that Gazebo gets.
- The figure 8, the gate and the eight C++ controllers are the real ones, called through a small C bridge (`controllers/shared/bridge.cpp`). MPC and RL are Python and run directly.
- The torque arrives two steps late, to copy the delay between measuring and pushing.

Gazebo runs the same code through the whole ROS 2 chain, and `evaluation/check.py` puts such a run beside the expected scores.

## Alternatives

- **Only Gazebo.** Closer to a real robot, but too slow for so many tuning flights.
- **A Python copy of the controllers.** No bridge, but the copies would slowly become different from the C++ code.

## Consequences

- The quick simulator is simpler than Gazebo, and the tuned averages are only 0.4 cm apart, so I don't read them as an order.
- The simulated arm and the controllers use the same equations, so the model is perfect unless I hide weight on purpose. That is partly why the figure 8 errors are so small.
- Nothing can touch anything, and joints don't stop at their limits. I work out crashes afterwards.
- Time stands still while a controller thinks. [006](006-plan-the-pull-at-the-snap.md) shows what a delay does to PID.
