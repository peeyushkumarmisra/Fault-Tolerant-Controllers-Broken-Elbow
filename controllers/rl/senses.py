"""
senses.py
What:  What RL's three networks feel, how they think, and the flat arm they practise on. Practice
       and real runs use these same functions, so the networks always feel the same thing.
Core:  everything except load_nets
Shell: load_nets (it reads a file)
"""

from pathlib import Path

import numpy as np

from controllers.nn_smc.train_pull import hang_weight

NET_FILE = Path(__file__).resolve().parent / "policy.npz"
NETS = ("draw", "rescue", "calm")
LAYERS = 3
# rough sizes, to bring every input to about -1 to 1
FAST, QUICK = 5.0, 2.0  # rad/s, rad/s^2
FINE, COARSE = 5e-4, 1e-2  # rad of error
FINE_SPEED, COARSE_SPEED = 5e-3, 5e-2  # rad/s of error
SUMMED, HEAVY, CUT = 1e-3, 20.0, 3.0  # rad s, N m, and where an input stops growing
NEAR = 0.5  # rad from the end of the shoulder's room
STILL_LINK, STILL_SPEED, STILL_TURN = 0.3, 0.4, 0.2  # almost calm: share, rad/s, rad


def one_kilo(arm, gravity: float) -> np.ndarray:
    """
    Purpose:    What one hidden kilogram at the hand adds to the flat arm.
    Input:      arm (7,), see flat_arm. gravity m/s^2.
    Output:     (7,), the same numbers as flat_arm; the lengths stay as they are.
    Complexity: O(1).
    Hazards:    None.
    """
    extra = hang_weight(arm, np.ones(1), gravity)[:, 0] - arm
    extra[5:] = arm[5:]
    return extra


def torque_for(angles, speeds, wanted, arm) -> np.ndarray:
    """
    Purpose:    Torque that a motion takes.
    Input:      angles rad, speeds rad/s, wanted rad/s^2, each (2, n): shoulder and elbow.
                arm (7, n).
    Output:     (2, n) N m.
    Complexity: O(n).
    Hazards:    None.
    """
    shoulder_inertia, elbow_inertia, coupling, weight1, weight2 = arm[:5]
    coupled, swing = coupling * np.cos(angles[1]), coupling * np.sin(angles[1])
    load = weight2 * np.cos(angles[0] + angles[1])
    shoulder = (shoulder_inertia + 2 * coupled) * wanted[0] + (elbow_inertia + coupled) * wanted[1]
    shoulder += load + weight1 * np.cos(angles[0])
    shoulder -= swing * speeds[1] * (2 * speeds[0] + speeds[1])
    elbow = (elbow_inertia + coupled) * wanted[0] + elbow_inertia * wanted[1]
    return np.stack([shoulder, elbow + swing * speeds[0] ** 2 + load])


def accelerate(state, torque, arm) -> np.ndarray:
    """
    Purpose:    What many flat arms do under a torque.
    Input:      state (4, n): shoulder and elbow rad, their speeds rad/s. torque (2, n) N m.
                arm (7, n).
    Output:     (2, n) rad/s^2.
    Complexity: O(n).
    Hazards:    None.
    """
    rest = torque - torque_for(state[:2], state[2:], np.zeros_like(state[:2]), arm)
    coupled = arm[2] * np.cos(state[1])
    a, b, c = arm[0] + 2 * coupled, arm[1] + coupled, arm[1]
    return np.stack([c * rest[0] - b * rest[1], a * rest[1] - b * rest[0]]) / (a * c - b * b)


def hand(state, arm) -> np.ndarray:
    """
    Purpose:    Where the hands are.
    Input:      state (4, n) or (2, n), angles first. arm (7, n).
    Output:     (2, n) m, forward and up from the shoulder.
    Complexity: O(n).
    Hazards:    None.
    """
    tip, (link1, link2) = state[0] + state[1], arm[5:]
    forward = link1 * np.cos(state[0]) + link2 * np.cos(tip)
    return np.stack([forward, link1 * np.sin(state[0]) + link2 * np.sin(tip)])


def old_line(state, arm) -> np.ndarray:
    """
    Purpose:    The line that link 2 lies on at the snap.
    Input:      state (4, n) at the snap. arm (7, n).
    Output:     (4, n): the hand, m, then the direction from the hand back to the elbow.
    Complexity: O(n).
    Hazards:    None.
    """
    tip = state[0] + state[1]
    return np.concatenate([hand(state, arm), -np.stack([np.cos(tip), np.sin(tip)])])


def measure(state, line, arm) -> tuple[np.ndarray, np.ndarray]:
    """
    Purpose:    The benchmark right now, the same as worst_stray in evaluation/scores.py.
    Input:      state (4, n). line (4, n), from old_line. arm (7, n).
    Output:     (n,) m the hand has slid back along the line, (n,) m it is away from it.
    Complexity: O(n).
    Hazards:    Pushing past the old hand counts as straying.
    """
    away, along = hand(state, arm) - line[:2], line[2:]
    slid = (away * along).sum(axis=0)
    return slid, np.hypot(*(away - np.maximum(slid, 0.0) * along))


def feel_draw(error, speed_error, summed, kg, load, target, last) -> np.ndarray:
    """
    Purpose:    What the drawing network feels.
    Input:      error rad and speed_error rad/s, wanted minus real, summed rad s, last action:
                each (2, n), shoulder and elbow. kg (n,) hidden weight noticed. load (2, n) N m,
                what one hidden kilogram takes in this motion. target (3, 2, n) from the figure 8.
    Output:     (n, 23) float32.
    Complexity: O(n).
    Hazards:    Any change here makes trained networks useless.
    """
    sizes = ((error, COARSE), (error, FINE), (speed_error, COARSE_SPEED))
    sizes += ((speed_error, FINE_SPEED), (summed, SUMMED))
    felt = [np.clip(value / size, -CUT, CUT) for value, size in sizes]
    felt += [kg[None], kg * load / HEAVY, np.sin(target[0]), np.cos(target[0])]
    felt += [target[1], target[2] / QUICK, last]
    return np.concatenate(felt).T.astype(np.float32)


def feel_rescue(state, line, stray, time, kg, last, arm) -> np.ndarray:
    """
    Purpose:    What the rescue network feels.
    Input:      state (4, n). line (4, n): the hand at the snap, m, and the direction back along
                link 2's old line. stray (n,) m, the worst so far. time (n,) since the snap, share
                of the longest rescue. kg (n,) hidden weight noticed. last (n,) action. arm (7, n).
    Output:     (n, 15) float32.
    Complexity: O(n).
    Hazards:    Any change here makes trained networks useless.
    """
    tip, away, along = state[0] + state[1], hand(state, arm) - line[:2], line[2:]
    slid = (away * along).sum(axis=0) / arm[6]
    beside = away[1] * along[0] - away[0] * along[1]
    felt = [np.sin(state[0]), np.cos(state[0]), np.sin(tip), np.cos(tip)]
    felt += [state[2] / FAST, state[3] / FAST, (state[2] + state[3]) / FAST, *along]
    felt += [slid, beside, stray, time, kg, last]
    return np.stack(felt, axis=1).astype(np.float32)


def feel_calm(state, kg, lowest, highest: float, last) -> np.ndarray:
    """
    Purpose:    What the calming network feels.
    Input:      state (4, n). kg (n,) hidden weight noticed. lowest (n,) and highest rad, the
                shoulder's room. last (n,) action.
    Output:     (n, 16) float32.
    Complexity: O(n).
    Hazards:    Any change here makes trained networks useless.
    """
    tip, up = state[0] + state[1], state[0] - np.pi / 2
    felt = [np.sin(state[0]), np.cos(state[0]), np.sin(tip), np.cos(tip)]
    felt += [state[2] / FAST, (state[2] + state[3]) / FAST, up, kg, lowest]
    felt += [
        np.clip(state[0] - lowest, 0, NEAR) / NEAR,
        np.clip(highest - state[0], 0, NEAR) / NEAR,
    ]
    felt += [last, np.tanh(np.cos(tip) / STILL_LINK)]
    felt += [np.tanh((state[2] + state[3]) / STILL_SPEED), np.tanh(state[2] / STILL_SPEED)]
    return np.stack([*felt, np.tanh(up / STILL_TURN)], axis=1).astype(np.float32)


def think(net: list, felt) -> np.ndarray:
    """
    Purpose:    One network's choice.
    Input:      net, from load_nets: (weights, offsets) per layer. felt (n, senses).
    Output:     (n, actions), between -1 and 1.
    Complexity: O(n x neurons^2).
    Hazards:    None.
    """
    for weights, offsets in net[:-1]:
        felt = np.tanh(felt @ weights.T + offsets)
    weights, offsets = net[-1]
    return np.clip(felt @ weights.T + offsets, -1.0, 1.0)


def load_nets(file=NET_FILE) -> dict:
    """
    Purpose:    Reads the trained networks.
    Input:      file, written by train_rl.
    Output:     dict: name -> list of (weights, offsets). Networks not trained yet are missing.
    Complexity: O(file size).
    Hazards:    FileNotFoundError if nobody has trained yet.
    """
    # CONTRACT
    if not Path(file).exists():
        raise FileNotFoundError(
            "RL has not been trained yet: run 'python3 -m controllers.rl.train_rl'"
        )
    with np.load(file) as saved:
        return {
            name: [(saved[f"{name}_w{i}"], saved[f"{name}_b{i}"]) for i in range(LAYERS)]
            for name in NETS
            if f"{name}_w0" in saved
        }
