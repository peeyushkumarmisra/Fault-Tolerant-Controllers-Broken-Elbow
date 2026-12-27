"""
rl.py
What:  Reinforcement learning: three small networks that learned by practice what torque to give.
       One draws the 8, one pulls the dead link back along its own line, one calms the arm.
Core:  none
Shell: Weigher, Rl (they remember what happened before)
"""

from collections import deque

import numpy as np

from controllers.nn_smc.train_pull import flat_arm
from controllers.rl.senses import (
    NET_FILE,
    NETS,
    feel_calm,
    feel_draw,
    feel_rescue,
    load_nets,
    measure,
    old_line,
    one_kilo,
    think,
    torque_for,
)  # fmt: skip
from controllers.shared.arm import Arm, load_urdf
from controllers.shared.bridge import Run

SHOULDER, JOINTS = 1, 4
FLAT = slice(1, 3)  # shoulder and elbow among the four joints
CLOSE = 1e-9


class Weigher:
    """Works out the hidden weight at the hand from the torque that the arm model misses."""

    def __init__(self, arm, extra, limit: float, gains: dict, delay: int):
        """
        Purpose:    Starts with nothing noticed.
        Input:      arm (7,), see flat_arm. extra (7,), see one_kilo. limit N m. gains,
                    tunable.rl.draw. delay, control steps until a torque arrives.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self.arm, self.extra = arm[:, None], extra[:, None]
        self.limit, self.memory, self.most = limit, gains["weigh_time_s"], gains["heaviest_kg"]
        self.missed, self.size, self.before = 0.0, 1.0, None
        self.asked = deque(maxlen=delay + 1)

    def look(self, angles, speeds, dt: float) -> float:
        """
        Purpose:    Compares the torque of a moment ago with what the arm did.
        Input:      angles (2,) rad, speeds (2,) rad/s, shoulder and elbow. dt s.
        Output:     float kg.
        Complexity: O(1).
        Hazards:    Call it once per control step, then add what was asked to self.asked.
        """
        if self.before is not None and dt > 0 and len(self.asked) == self.asked.maxlen:
            old = [value[:, None] for value in self.before]
            moved = (speeds[:, None] - old[1]) / dt
            load = torque_for(*old, moved, self.extra)[:, 0]
            felt = np.clip(self.asked[0], -self.limit, self.limit)
            missing = felt - torque_for(*old, moved, self.arm)[:, 0]
            share = min(dt / self.memory, 1.0)
            self.missed += share * (load @ missing - self.missed)
            self.size += share * (load @ load - self.size)
        self.before = (angles.copy(), speeds.copy())
        return float(np.clip(self.missed / self.size, 0.0, self.most))


class Rl:
    """Runs the trained networks. The same two calls as every other controller."""

    def __init__(self, params: dict, params_path, net_file=NET_FILE):
        """
        Purpose:    Loads the trained networks.
        Input:      params dict. params_path to the numbers. net_file from training.
        Output:     None.
        Complexity: O(file size).
        Hazards:    FileNotFoundError if nobody has trained them yet. ValueError if the training
                    was not finished.
        """
        self.nets = load_nets(net_file)
        # CONTRACT
        if missing := [name for name in NETS if name not in self.nets]:
            raise ValueError(f"these RL networks are not trained yet: {', '.join(missing)}")
        self.gains, fixed = params["tunable"]["rl"], params["fixed"]
        self.arm = Arm(params, load_urdf(str(params_path)))
        self.figure8 = Run("none", params_path, "")
        self.flat = flat_arm(params)[:, None]
        self.extra = one_kilo(self.flat[:, 0], fixed["arm"]["gravity_m_s2"])[:, None]
        delay = int(fixed["control"]["quick_sim_delay_steps"])
        limit = fixed["arm"]["max_torque_nm"]
        self.weigher = Weigher(self.flat[:, 0], self.extra[:, 0], limit, self.gains["draw"], delay)
        self.kg, self.summed, self.action = 0.0, np.zeros(2), np.zeros(2)
        self.next_choice, self.part, self.snap = 0.0, "draw", 0.0
        self.line, self.lowest, self.stray, self.slid = np.zeros((4, 1)), 0.0, 0.0, 0.0

    def command(self, q, dq, time: float, failed: bool, dt: float) -> np.ndarray:
        """
        Purpose:    Torque now.
        Input:      q (4,) rad. dq (4,) rad/s. time s. failed, True after the snap. dt s.
        Output:     (4,) N m.
        Complexity: O(network size), every control_step_s of the part that is running.
        Hazards:    Only as good as its training. Call it once per control step.
        """
        q, dq = np.asarray(q, dtype=float), np.asarray(dq, dtype=float)
        if not failed:
            return self._draw(q, dq, time, dt)
        state = np.concatenate([q[FLAT], dq[FLAT]])[:, None]
        if self.part == "draw":
            self._start_rescue(state, time)
        if self.part == "rescue":
            self._measure(state, time)
        if time >= self.next_choice - CLOSE:
            self.action = self._choose(state, time)
            self.next_choice = time + self.gains[self.part]["control_step_s"]
        # the base still works, so it holds the arm in its own plane
        steady = np.zeros(JOINTS)
        steady[0] = -self.gains["draw"]["spring"] * q[0] - self.gains["draw"]["brake"] * dq[0]
        torque = self.arm.inertia(q) @ steady + self.arm.bias(q, dq)
        torque[SHOULDER] = self.gains["torque_nm"] * self.action[0]
        torque[SHOULDER + 1 :] = 0.0
        return torque

    def _draw(self, q, dq, time, dt):
        gains, target = self.gains["draw"], self.figure8.target(time)
        error, slower = target[0] - q, target[1] - dq
        self.kg = self.weigher.look(q[FLAT], dq[FLAT], dt)
        self.summed += dt * (error[FLAT] - self.summed / gains["forget_s"])
        if time >= self.next_choice - CLOSE:
            flat = target[:, FLAT, None]
            load = torque_for(*flat, self.extra)
            now = [value[:, None] for value in (error[FLAT], slower[FLAT], self.summed)]
            felt = feel_draw(*now, np.array([self.kg]), load, flat, self.action[:, None])
            self.action = think(self.nets["draw"], felt)[0]
            self.next_choice = time + gains["control_step_s"]
        wanted = target[2] + gains["spring"] * error + gains["brake"] * slower
        torque = self.arm.inertia(q) @ wanted + self.arm.bias(q, dq)
        torque[FLAT] += gains["torque_nm"] * self.action
        self.weigher.asked.append(torque[FLAT].copy())
        return torque

    def _start_rescue(self, state, time):
        self.line, self.lowest = old_line(state, self.flat), state[0, 0] - self.gains["dip_rad"]
        self.part, self.snap, self.next_choice, self.action = "rescue", time, time, np.zeros(1)

    def _measure(self, state, time):
        slid, stray = measure(state, self.line, self.flat)
        self.stray = max(self.stray, float(stray[0]))
        back = slid[0] >= self.flat[6, 0] + self.gains["rescue"]["overshoot_m"]
        if back or time - self.snap >= self.gains["rescue"]["longest_s"]:
            self.part, self.next_choice = "calm", time

    def _choose(self, state, time):
        kg = np.array([self.kg])
        if self.part == "rescue":
            share = np.array([(time - self.snap) / self.gains["rescue"]["longest_s"]])
            stray = np.array([self.stray])
            felt = feel_rescue(state, self.line, stray, share, kg, self.action, self.flat)
        else:
            lowest = np.array([self.lowest])
            felt = feel_calm(state, kg, lowest, self.gains["highest_rad"], self.action)
        return think(self.nets[self.part], felt)[0]
