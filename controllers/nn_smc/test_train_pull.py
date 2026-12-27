"""
test_train_pull.py
What:  Checks the practice of the network that chooses NN-SMC's pull.
Core:  none
Shell: the tests
"""

from copy import deepcopy

import numpy as np
import pytest

from controllers.nn_smc import train_pull as tp
from controllers.shared.arm import PARAMS_FILE, Arm, load_params, load_urdf

PARAMS = load_params()
LIMIT = PARAMS["fixed"]["arm"]["max_torque_nm"]


@pytest.fixture
def practice():
    return tp.Practice(PARAMS, np.random.default_rng(0))


def test_flat_arm_moves_like_the_full_one():
    """The network practises on the flat arm, so it must be the same arm, weight included."""
    kg = PARAMS["fixed"]["scenarios"]["heavy_load_kg"]
    full = Arm(PARAMS, load_urdf(str(PARAMS_FILE), heavy=True))
    flat = tp.hang_weight(tp.flat_arm(PARAMS), np.array([kg]), 9.8)
    now = np.array([[0.7], [-1.3], [1.5], [-2.0]])
    got = tp.accelerate(now, np.array([4.0]), flat, LIMIT)[:, 0]
    q, dq = np.array([0, 0.7, -1.3, 0]), np.array([0, 1.5, -2.0, 0])
    need = full.inertia(q)[:3, :3] @ np.array([0, *got]) + full.bias(q, dq)[:3]
    assert got[0] == pytest.approx(4.0)
    assert need[2] == pytest.approx(0.0, abs=1e-6), "the dead elbow can't push"
    assert abs(need[1]) <= LIMIT


def test_never_practises_with_the_weight_kept_for_the_test(practice):
    """Otherwise the 0.75 kg test would only show what it was trained for."""
    low, high = PARAMS["tunable"]["nn_smc"]["training"]["unseen_kg"]
    _, kg = practice.snaps(20000)
    assert low < PARAMS["fixed"]["scenarios"]["heavy_load_kg"] < high
    assert not ((kg > low) & (kg < high)).any()
    assert kg.max() > high


def test_backpropagation_matches_trying_it_out():
    """A wrong slope would still train, only badly, so nobody would notice."""
    random = np.random.default_rng(1)
    net = tp.PullNet(6, (3, 9), np.zeros(5), np.ones(5), random)
    senses, blame = random.normal(size=(4, 5)), random.normal(size=(4, 3, 9))
    lesson = net.lesson(net.think(senses)[1], blame)
    for number, slope in zip(net.weights + net.offsets, lesson, strict=True):
        cost = []
        for nudge in (1e-5, -2e-5):
            number.flat[0] += nudge
            cost.append((net.think(senses)[0] * blame).sum() / 4)
        number.flat[0] += 1e-5
        assert slope.flat[0] == pytest.approx((cost[0] - cost[1]) / 2e-5, rel=1e-4, abs=1e-8)


def test_trains_and_saves(tmp_path):
    """The whole chain once: practise, save, and find the same number of weights in the file."""
    params = deepcopy(PARAMS)
    params["tunable"]["nn_smc"]["training"] |= {
        "lesson_places": 1, "lesson_near_turns": [], "steps": 20,
        "first_lesson": {
            "spreads": [0.5], "tries_rounds": 2, "stay_close": 0.0, "learning_rounds": 2
        },
        "later_lessons": {
            "spreads": [0.5], "tries_rounds": 2, "stay_close": 0.1, "learning_rounds": 2
        },
    }  # fmt: skip
    net = tp.train(params, seed=1, turns=1)
    tp.save(net, PARAMS, tmp_path / "net.yaml")
    saved = load_params(tmp_path / "net.yaml")
    assert len(saved["weights_2"]) == net.weights[1].size
    assert saved["limit_nm"] == LIMIT
