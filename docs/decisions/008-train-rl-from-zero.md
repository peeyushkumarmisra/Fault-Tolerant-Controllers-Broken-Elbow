# 008: Train RL from zero, without a teacher

**Status:** Accepted, December 2026

## Context

RL has no gains to tune, so I have to train it. It could first copy good pulls from another controller (a teacher), or find its own way by practice.

## Decision

I train RL from zero, and it never sees a pull from another controller. It is three small networks (draw, rescue and calm) that start from random numbers and learn with PPO on a fast, flat model of the arm.

- The rescue network is rewarded for the score itself: a small worst stray, and getting link 2 all the way back.
- I let it practise with hidden weights, but never between 0.6 and 0.9 kg. That keeps the test with 0.75 kg fair.

## Alternatives

- **Copy searched pulls first.** On the simplified arm this reached 43.0 cm, about 0.4 to 0.6 cm better than RL's own training there. But RL would then mostly be a copy of a planner, and neural network SMC already learns from a teacher.
- **Search at the snap, like the other nine.** Then RL would no longer decide by itself.

## Consequences

- RL averages 43.4 cm, the highest of the ten averages. It is only 0.4 cm above the lowest, so I count it as a tie.
- Luck matters: four equal runs with different random starts gave 43.42, 43.44, 43.55 and 44.89 cm. The one in the project is 43.42, and one extra run reached 43.28.
- With the hidden 0.75 kg it averages 44.4 cm, close to neural network SMC and adaptive with 44.6. I did not tune most of the other controllers for hidden weight.
- It answers in about 0.04 ms on average, but training takes hours, and the network only fits this arm and 100 N m.
- "From zero" has a limit: the draw network only adds torque to what the arm model already asks for.
