"""
test_mpc.py
What:  Checks the MPC: its formulas, its limits, and that it can draw and save.
Core:  none
Shell: the tests
"""

import numpy as np
import pytest

from controllers.mpc.mpc import Mpc, arm_equations
from controllers.mpc.planned_slide import PlannedSlide
from controllers.shared.arm import PARAMS_FILE, Arm, load_params, load_urdf
from controllers.shared.bridge import find_library

PARAMS = load_params()
ARM = Arm(PARAMS, load_urdf())


def built() -> bool:
    """Purpose: True if the C++ code is there. The figure 8 lives in it."""
    try:
        return find_library().exists()
    except FileNotFoundError:
        return False


needs_cpp = pytest.mark.skipif(not built(), reason="run 'colcon build' first")


# shoulder and elbow angle, then their speeds, when the elbow dies at each spot
SNAPPED = {
    "edge": (0.921, -1.975, 0.345, 0.045),
    "crossing": (0.740, -1.532, -0.591, 0.723),
    "centre": (0.482, -0.950, 0.203, 0.055),
}
# worst stray the plan may expect, m: a little above what it finds
GOOD_PLAN = {"edge": 0.92, "crossing": 0.37, "centre": 0.035}


@pytest.fixture(scope="module")
def slide():
    """Purpose: building the planners takes a second, so the tests share one."""
    return PlannedSlide(PARAMS, *arm_equations(PARAMS))


@pytest.mark.parametrize("seed", range(10))
def test_formulas_match_the_urdf(seed):
    """Purpose: the planner must believe in the same arm that Gazebo shows."""
    rng = np.random.default_rng(seed)
    q, dq, torque = rng.uniform(-1.2, 1.2, 4), rng.uniform(-2, 2, 4), rng.uniform(-40, 40, 4)
    needed, points = arm_equations(PARAMS)
    mine = np.asarray(needed(q, dq, ARM.accelerate(q, dq, torque))).ravel()
    assert mine == pytest.approx(torque, abs=0.1)
    elbow, hand = ARM.link2(q)
    mine = [np.asarray(p).ravel() + ARM.shoulder for p in points(q)]
    assert mine[0] == pytest.approx(elbow, abs=1e-9)
    assert mine[1] == pytest.approx(hand, abs=1e-9)


@pytest.mark.parametrize("snap", SNAPPED)
def test_plans_a_full_slide_at_every_snap(slide, snap):
    """Purpose: a plan that never gets link 2 all the way back is no rescue."""
    slide.reset()
    state = np.array(SNAPPED[snap])
    assert abs(slide.torque(state, 0.0)) <= slide.limit + 1e-6
    assert slide.sliding
    old = np.asarray(slide.hand(state[:2])).ravel()
    last = np.asarray(slide.hand(slide.plan["states"][-1, :2])).ravel()
    assert (last - old) @ slide.line[2:] >= slide.full
    assert slide.plan["stray"] < GOOD_PLAN[snap]
    # the next arm is below, so the shoulder may hardly dip
    assert slide.plan["states"][:, 0].min() >= slide.lowest - 1e-6


def test_keeps_the_worst_stray_it_had(slide):
    """Purpose: planning again can't undo what already happened."""
    slide.reset()
    state = np.array(SNAPPED["centre"])
    slide.torque(state, 0.0)
    slide.worst = 0.2
    slide.torque(state, slide.next_solve)
    assert slide.plan["stray"] >= slide.worst - 1e-6


@needs_cpp
def test_respects_limit_and_dead_motors():
    """Purpose: the plan itself must obey the rules, not only the gate after it."""
    mpc = Mpc(PARAMS, PARAMS_FILE)
    pose = mpc.figure8.target(8.0)[0]
    torque = mpc.command(pose, np.zeros(4), 8.0, False, 0.001)
    limit = PARAMS["fixed"]["arm"]["max_torque_nm"] + 1e-6
    assert np.abs(torque).max() <= limit
    torque = mpc.command(pose, np.zeros(4), 8.1, True, 0.001)
    assert np.abs(torque).max() <= limit
    assert torque[2:] == pytest.approx(np.zeros(2), abs=1e-6)


@needs_cpp
def test_holds_the_plan_between_solves():
    """Purpose: planning every millisecond would be far too slow."""
    mpc = Mpc(PARAMS, PARAMS_FILE)
    pose = mpc.figure8.target(8.0)[0]
    first = mpc.command(pose, np.zeros(4), 8.0, False, 0.001).copy()
    assert mpc.command(pose + 0.01, np.zeros(4), 8.001, False, 0.001) == pytest.approx(first)
