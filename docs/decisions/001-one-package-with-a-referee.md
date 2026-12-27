# 001: One ROS 2 package, with a referee that owns everything common

**Status:** Accepted, December 2026

## Context

My comparison is only fair if all ten controllers get exactly the same target, snap moment, torque limit and log. If every controller handled these itself, one small difference could look like a better controller.

## Decision

The whole project is one ROS 2 package, `broken_elbow`. One node in it, the referee (`arena/referee_node.cpp`), owns everything that must be the same:

- It sends the target of the figure 8 and decides when the elbow dies.
- It passes every torque through a gate, which cuts it to the limit and sets both elbow motors to 0 after the snap.
- It writes the log.

A controller only receives the joints, the target and "the elbow is dead", and answers with torque. Its files are in one flat folder, `controllers/<name>/`.

## Alternatives

- **One package per controller, plus one for the shared code.** Cleaner borders, but eleven packages to build and keep in step.
- **Every controller limits its own torque.** One node fewer, but then the fairness depends on ten pieces of code.

## Consequences

- A controller can't break the torque limit or keep the elbow alive, even by mistake.
- An error in the referee is an error in all ten of my results. The extra hop through it also costs a little time in every step.
- All eight C++ controllers are built into one library, so if one doesn't compile, none of them do.
- MPC and RL are written in Python, so they need a second node (`python_node.py`).
