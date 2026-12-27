"""
mpc.py
What:  Model predictive control: plans ahead again and again, within the torque limit, and uses the
       first piece of every plan. After the snap, planned_slide.py plans the way out.
Core:  arm_equations, build_planner (they only build formulas)
Shell: Mpc (it keeps its last plan between calls)
"""

import casadi as ca
import numpy as np

from controllers.mpc.planned_slide import QUIET, PlannedSlide
from controllers.shared.bridge import Run

JOINTS = 4
STATES = 2 * JOINTS


def arm_equations(params: dict) -> tuple[ca.Function, ca.Function]:
    """
    Purpose:    The arm's equations as formulas, so the planner can look ahead.
    Input:      params dict.
    Output:     needed(q (4,), dq (4,), acceleration (4,)) -> torque (4,) that gives it, N m.
                points(q (4,)) -> elbow (3,) m, hand (3,) m, from the shoulder.
    Complexity: O(1) to evaluate.
    Hazards:    Must match the URDF; test_mpc.py compares the two.
    """
    size = params["fixed"]["arm"]
    q, dq, accel = (ca.SX.sym(name, JOINTS) for name in ("q", "dq", "accel"))
    base, tip = q[0], q[1] + q[2]
    up = ca.vertcat(0, 0, 1)
    ahead = ca.vertcat(ca.cos(base), ca.sin(base), 0)
    side = ca.vertcat(-ca.sin(base), ca.cos(base), 0)
    link1 = ca.cos(q[1]) * ahead + ca.sin(q[1]) * up
    ball_x = ca.cos(tip) * ahead + ca.sin(tip) * up
    ball_z = -ca.sin(tip) * ahead + ca.cos(tip) * up
    elbow = size["link1_length_m"] * link1
    hand = elbow + size["link2_length_m"] * (ca.cos(q[3]) * ball_x + ca.sin(q[3]) * side)

    # movement energy: two point weights, plus the spin of the turret and both links
    spin1 = dq[0] * up - dq[1] * side
    spin2 = spin1 - dq[2] * side + dq[3] * ball_z
    elbow_speed, hand_speed = ca.jtimes(elbow, q, dq), ca.jtimes(hand, q, dq)
    moving = (
        size["link1_mass_kg"] * ca.sumsqr(elbow_speed)
        + size["link2_mass_kg"] * ca.sumsqr(hand_speed)
        + size["link_inertia_kgm2"] * (ca.sumsqr(spin1) + ca.sumsqr(spin2))
        + size["turret_inertia_kgm2"] * dq[0] ** 2
    ) / 2
    lifted = size["gravity_m_s2"] * (
        size["link1_mass_kg"] * elbow[2] + size["link2_mass_kg"] * hand[2]
    )

    inertia = ca.hessian(moving, dq)[0]
    push = ca.mtimes(inertia, dq)
    bias = ca.jtimes(push, q, dq) - ca.gradient(moving, q) + ca.gradient(lifted, q)
    needed = ca.Function("needed", [q, dq, accel], [ca.cse(ca.mtimes(inertia, accel) + bias)])
    return needed, ca.Function("points", [q], [elbow, hand])


def build_planner(params: dict, needed: ca.Function):
    """
    Purpose:    Writes the figure 8's planning problem once, so each solve is fast.
    Input:      params dict. needed from arm_equations.
    Output:     (solver, lower, upper): the solver and the limits of its unknowns.
    Complexity: O(steps ahead) to build.
    Hazards:    Unknowns are stacked as all torques, then all states.
    """
    gains, limit = params["tunable"]["mpc"], params["fixed"]["arm"]["max_torque_nm"]
    steps, length = int(gains["steps_ahead"]), gains["step_s"]
    start, goal = ca.SX.sym("start", STATES), ca.SX.sym("goal", STATES, steps)
    torques, states = ca.SX.sym("u", JOINTS, steps), ca.SX.sym("x", STATES, steps)

    cost, rules, last = 0, [], start
    for k in range(steps):
        torque, state = torques[:, k], states[:, k]
        # the arm's equations in the middle of the step, so nothing has to be turned around
        middle, change = (last + state) / 2, (state - last) / length
        rules.append(change[:JOINTS] - middle[JOINTS:])
        rules.append(needed(middle[:JOINTS], middle[JOINTS:], change[JOINTS:]) - torque)
        error = state - goal[:, k]
        cost += gains["angle_cost"] * ca.sumsqr(error[:JOINTS])
        cost += gains["speed_cost"] * ca.sumsqr(error[JOINTS:])
        cost += gains["torque_cost"] * ca.sumsqr(torque)
        last = state

    problem = {
        "x": ca.veccat(torques, states), "p": ca.veccat(start, goal), "f": cost,
        "g": ca.vertcat(*rules),
    }  # fmt: skip
    fast = {"ipopt.max_iter": 30, "ipopt.warm_start_init_point": "yes", "ipopt.tol": 1e-4}
    solver = ca.nlpsol("planner", "ipopt", problem, QUIET | fast)
    # the plan may never use more torque than the gate allows
    top = np.r_[np.full(JOINTS * steps, limit), np.full(STATES * steps, np.inf)]
    return solver, -top, top


class Mpc:
    """Plans ahead. The same two calls as every other controller."""

    def __init__(self, params: dict, params_path):
        """
        Purpose:    Builds the planners.
        Input:      params dict. params_path, for the figure 8 it has to look ahead on.
        Output:     None.
        Complexity: A few seconds, once.
        Hazards:    Needs the C++ code to be built (figure 8).
        """
        self.params, self.gains = params, params["tunable"]["mpc"]
        self.steps, self.limit = (
            int(self.gains["steps_ahead"]),
            params["fixed"]["arm"]["max_torque_nm"],
        )
        self.figure8 = Run("none", params_path, "")
        needed, points = arm_equations(params)
        self.draw = build_planner(params, needed)
        self.rescue = PlannedSlide(params, needed, points)
        self.reset()

    def reset(self):
        """
        Purpose:    Forgets the last plan, for a new run.
        Input:      None.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self.next_solve, self.torque, self.guess, self.base = 0.0, np.zeros(JOINTS), None, None
        self.rescue.reset()

    def command(self, q, dq, time: float, failed: bool, dt: float) -> np.ndarray:
        """
        Purpose:    Torque now, from the newest plan.
        Input:      q (4,) rad. dq (4,) rad/s. time s. failed, True after the snap. dt s.
        Output:     (4,) N m.
        Complexity: One planning problem every solve_every_s, O(1) in between.
        Hazards:    Between plans the torque is held, so a slow computer makes it clumsy.
        """
        if failed:
            return self._save(np.asarray(q, dtype=float), np.asarray(dq, dtype=float), time)
        if time >= self.next_solve:
            self._plan(np.r_[q, dq], time)
            self.next_solve = time + self.gains["solve_every_s"]
        return self.torque

    def _save(self, q, dq, time):
        # the base only has to stay where it was; the shoulder does the work
        if self.base is None:
            self.base = q[0]
        hold = self.gains["hold_base"]
        base = hold["spring"] * (self.base - q[0]) - hold["brake"] * dq[0]
        shoulder = self.rescue.torque(np.r_[q[1:3], dq[1:3]], time)
        return np.r_[np.clip([base, shoulder], -self.limit, self.limit), 0.0, 0.0]

    def _plan(self, state, time):
        # turn endless joints back to the same lap as the targets
        state = state.copy()
        state[:JOINTS] = np.remainder(state[:JOINTS] + np.pi, 2 * np.pi) - np.pi
        ahead = time + self.gains["step_s"] * np.arange(1, self.steps + 1)
        goal = np.concatenate([self.figure8.target(t)[:2].ravel() for t in ahead])
        solver, low, high = self.draw
        if self.guess is None:
            still = np.tile(state, self.steps)
            self.guess = np.r_[np.zeros(JOINTS * self.steps), still]
        rules = np.zeros(STATES * self.steps)
        plan = solver(x0=self.guess, p=np.r_[state, goal], lbx=low, ubx=high, lbg=rules, ubg=rules)
        best = np.asarray(plan["x"]).ravel()
        # NEGATIVE SPACE
        if not np.isfinite(best).all():
            raise RuntimeError("MPC could not find a plan")
        self.guess, self.torque = best, best[:JOINTS]
