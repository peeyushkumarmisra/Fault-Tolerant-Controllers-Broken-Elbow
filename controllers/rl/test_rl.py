"""
test_rl.py
What:  Checks that RL practises on the right arm, with the right score, and that the whole chain
       from training to torque works.
Core:  none
Shell: the tests
"""

from copy import deepcopy

import numpy as np
import pytest

from controllers.mpc.test_mpc import needs_cpp
from controllers.nn_smc.train_pull import flat_arm, hang_weight
from controllers.rl import senses
from controllers.shared.arm import PARAMS_FILE, Arm, load_params, load_urdf
from evaluation.scores import gap_between, worst_stray

pytest.importorskip("stable_baselines3")

PARAMS = load_params()
RL, FIXED = PARAMS["tunable"]["rl"], PARAMS["fixed"]
FEW = 64
TINY, LITTLE = 1e-9, 0.02  # m
pytestmark = needs_cpp


def quick_params() -> dict:
    """Purpose: the same training, but so short that it learns nothing useful."""
    params = deepcopy(PARAMS)
    rl = params["tunable"]["rl"]
    rl |= {"exam_arms": FEW}
    for name in senses.NETS:
        rl[name] |= {"arms": FEW, "steps_per_update": 8, "batch_size": 256}
        rl[name]["stages"] = [
            {"million_steps": 0.001, "learning_rate": 1e-4, "noise": [0.1, 0.05]}
        ]
    rl["rescue"] |= {"pool_arms": 200}
    return params


@pytest.fixture
def rescue():
    """Purpose: a few arms whose elbows have just died."""
    from controllers.rl.practice import Rescue

    return Rescue(PARAMS, 0, FEW, warm=False)


def test_flat_arm_moves_like_the_full_one():
    """Purpose: the networks practise on the flat arm, so it must be the same arm."""
    kg = FIXED["scenarios"]["heavy_load_kg"]
    full = Arm(PARAMS, load_urdf(str(PARAMS_FILE), heavy=True))
    flat = hang_weight(flat_arm(PARAMS), np.array([kg]), FIXED["arm"]["gravity_m_s2"])
    state, torque = np.array([[0.7], [-1.3], [1.5], [-2.0]]), np.array([[30.0], [-5.0]])
    got = senses.accelerate(state, torque, flat)
    q, dq = np.array([0, 0.7, -1.3, 0]), np.array([0, 1.5, -2.0, 0])
    need = full.inertia(q)[:3, :3] @ np.array([0, *got[:, 0]]) + full.bias(q, dq)[:3]
    assert need[1:] == pytest.approx(torque[:, 0])
    assert senses.torque_for(state[:2], state[2:], got, flat) == pytest.approx(torque)


def test_practice_uses_the_benchmark():
    """Purpose: what RL is rewarded for must be what it is scored on."""
    from controllers.rl.practice import Rescue

    # one physics step per choice, so the test sees every state that the practice sees
    params = deepcopy(PARAMS)
    params["tunable"]["rl"]["rescue"] |= {"control_step_s": 0.004, "substeps": 1}
    rescue = Rescue(params, 0, FEW, warm=False)
    rescue.start = lambda who: None
    links = [both_ends(rescue)]
    done = np.zeros(FEW, dtype=bool)
    first, strays = np.zeros(FEW, dtype=int), np.zeros(FEW)
    for step in range(rescue.longest):
        rescue.step_async(np.ones((FEW, 1)))
        done_now = rescue.step_wait()[2]
        new = done_now & ~done
        first[new], strays[new] = step + 1, rescue.stray[new]
        done |= done_now
        links.append(both_ends(rescue))
    links = np.array(links)
    checked = 0
    for i in np.flatnonzero(first):
        scored, back = worst_stray(links[: first[i] + 1, i])
        if back:
            # the practice aims a little past the end, so it may see a little more
            assert scored - TINY <= strays[i] <= scored + LITTLE
            checked += 1
    assert checked > 0


def both_ends(arms) -> np.ndarray:
    """Purpose: elbow and hand of every flat arm. Output: (n, 2, 3) m."""
    ends = np.zeros((arms.num_envs, 2, 3))
    link1 = arms.arm[5]
    ends[:, 0, 0] = link1 * np.cos(arms.state[0])
    ends[:, 0, 2] = link1 * np.sin(arms.state[0])
    ends[:, 1][:, [0, 2]] = senses.hand(arms.state, arms.arm).T
    return ends


def test_reward_adds_up_to_the_stray(rescue):
    """Purpose: a pull that gets back with less stray must always earn more."""
    from controllers.rl.practice import stray_cost

    rules = RL["rescue"]
    rescue.start = lambda who: None
    total, done = np.zeros(FEW), np.zeros(FEW, dtype=bool)
    stray, back = np.zeros(FEW), np.zeros(FEW, dtype=bool)
    outside = np.zeros(FEW, dtype=bool)
    for _ in range(rescue.longest):
        rescue.step_async(np.ones((FEW, 1)))
        _, reward, now, _ = rescue.step_wait()
        total += np.where(done, 0.0, reward)
        outside |= ~done & (rescue.state[0] > RL["highest_rad"] - 0.05)
        new = now & ~done
        stray[new], back[new] = rescue.stray[new], rescue.slid[new] >= rescue.arm[6, new]
        done |= now
    clean = back & ~outside
    assert clean.any()
    wanted = rules["reward_scale"] * (rules["reward_back"] - stray_cost(stray, rules))
    assert total[clean] == pytest.approx(wanted[clean], abs=1e-4)


def test_never_practises_with_the_weight_kept_for_the_test():
    """Purpose: otherwise the 0.75 kg test would only show what it was trained for."""
    from controllers.rl.practice import Draw, Rescue

    low, high = RL["draw"]["unseen_kg"]
    assert low < FIXED["scenarios"]["heavy_load_kg"] < high
    for lesson in (Draw, Rescue):
        kg = lesson(PARAMS, 1, 5000).kg
        assert not ((kg > low) & (kg < high)).any()
        assert kg.max() > high


def test_gap_is_the_same_as_in_the_scores():
    """Purpose: the calming network must fear the same crash that is scored."""
    from controllers.rl.practice import link_gap

    points = np.random.default_rng(0).normal(size=(4, 3))
    many = link_gap(points[0][:, None], points[1][:, None], points[2], points[3])
    assert many[0] == pytest.approx(gap_between(*points))


def test_untrained_controller_says_so(tmp_path):
    """Purpose: a missing network must give a clear message, not a strange error."""
    from controllers.rl.rl import Rl

    with pytest.raises(FileNotFoundError, match="train"):
        Rl(PARAMS, PARAMS_FILE, tmp_path / "nothing.npz")


def test_train_save_load_command(tmp_path):
    """Purpose: the whole chain works. A few steps only, so it learns nothing useful."""
    from controllers.rl.rl import Rl
    from controllers.rl.train_rl import find_ends, save_net, train

    file, params = tmp_path / "policy.npz", quick_params()
    train(params, ("draw", "rescue"), file, 1, report=lambda line: None)
    nets = senses.load_nets(file)
    with pytest.raises(ValueError, match="calm"):
        Rl(PARAMS, PARAMS_FILE, file)
    # an untrained rescue may never get back, so let it pull with full force
    weights, offsets = nets["rescue"][-1]
    save_net("rescue", [*nets["rescue"][:-1], (0 * weights, offsets + 1)], file)
    assert len(find_ends(senses.load_nets(file)["rescue"], params, 1)["state"]) > 0
    train(params, ("calm",), file, 1, report=lambda line: None)
    controller = Rl(PARAMS, PARAMS_FILE, file)
    pose = controller.figure8.target(8.0)[0]
    healthy = controller.command(pose, np.zeros(4), 8.0, False, 0.001)
    broken = controller.command(pose, np.zeros(4), 8.1, True, 0.001)
    assert np.isfinite(healthy).all()
    assert broken[1] == pytest.approx(RL["torque_nm"])
    assert broken[2:] == pytest.approx(np.zeros(2))
