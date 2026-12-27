"""
planned_slide.py
What:  MPC's way out after the snap. It plans the whole slide at once: the shoulder torques, and
       how long it takes, that keep the hand's worst stray from link 2's old line as small as
       possible. Then it plans the rest again and again from where the arm really is.
Core:  flat_arm, build_slide_planner, build_settle_planner (they only build formulas)
Shell: PlannedSlide (it keeps its plan between calls)
"""

import casadi as ca
import numpy as np

SHOULDER, ELBOW = 1, 2  # where the flat arm's two joints sit among all four
FLAT = 4  # numbers in a flat state: shoulder and elbow angle, then their speeds
QUIET = {"ipopt.print_level": 0, "print_time": 0, "ipopt.sb": "yes", "expand": True}


def flat_arm(needed: ca.Function, points: ca.Function) -> tuple[ca.Function, ca.Function]:
    """
    Purpose:    The arm after the snap, seen from the side: only the shoulder pushes.
    Input:      needed and points, see mpc.arm_equations.
    Output:     push(angles (2,), speeds (2,), accelerations (2,)) -> torque (2,) it takes, N m.
                hand(angles (2,)) -> (2,) m, forward and up from the shoulder.
    Complexity: O(1) to evaluate.
    Hazards:    Only right while the arm stays in its own upright plane, as in every rescue.
    """
    angles, speeds, accel = (ca.SX.sym(name, 2) for name in ("angles", "speeds", "accel"))

    def all_four(pair):
        return ca.vertcat(0, pair[0], pair[1], 0)

    push = needed(all_four(angles), all_four(speeds), all_four(accel))[[SHOULDER, ELBOW]]
    hand = points(all_four(angles))[1]
    return (
        ca.Function("push", [angles, speeds, accel], [ca.cse(ca.simplify(push))]),
        ca.Function("hand", [angles], [ca.vertcat(hand[0], hand[2])]),
    )


def _motion(push, last, state, torque, length):
    # zero if the arm really gets from last to state. The arm's equations are used in the middle of
    # the step, which stays close even with long steps
    middle, change = (last + state) / 2, state - last
    left = push(middle[:2], middle[2:], change[2:] / length) - ca.vertcat(torque, 0)
    return ca.vertcat(change[:2] - length * middle[2:], length * left)


def build_slide_planner(push, hand, gains: dict, limit: float) -> ca.Function:
    """
    Purpose:    Writes the slide problem once, so each solve is fast.
    Input:      push, hand from flat_arm. gains, tunable.mpc.slide. limit N m.
    Output:     The solver. Unknowns: torques (steps + 1) as shares of the limit, states after each
                step, the worst stray squared, and the length in s.
                Given: the state now, link 2's old hand and the direction along its old line.
    Complexity: O(steps) to build.
    Hazards:    Rules come in this order: motion, stray, distance slid.
    """
    steps = int(gains["steps"])
    torques, states = ca.SX.sym("torques", steps + 1), ca.SX.sym("states", FLAT, steps)
    worst, length = ca.SX.sym("worst"), ca.SX.sym("length")
    start, line = ca.SX.sym("start", FLAT), ca.SX.sym("line", FLAT)
    motion, stray, last = [], [], start
    for k in range(steps):
        state, torque = states[:, k], limit * (torques[k] + torques[k + 1]) / 2
        motion.append(_motion(push, last, state, torque, length / steps))
        away, along = hand(state[:2]) - line[:2], line[2:]
        slid, aside = ca.dot(away, along), away[0] * along[1] - away[1] * along[0]
        # pushing past the old hand counts as straying too
        stray.append(aside**2 + ca.fmin(slid, 0) ** 2 - worst)
        last = state
    change = ca.sumsqr(torques[1:] - torques[:-1])
    problem = {
        "x": ca.vertcat(torques, ca.vec(states), worst, length), "p": ca.vertcat(start, line),
        "f": worst + gains["smooth_cost"] * change, "g": ca.vertcat(*motion, *stray, slid),
    }  # fmt: skip
    # the worst stray squared is tiny, so the solver has to look closely
    exact = {
        "ipopt.tol": gains["tolerance"], "ipopt.acceptable_tol": 10 * gains["tolerance"],
        "ipopt.max_iter": int(gains["most_tries"]), "ipopt.obj_scaling_factor": gains["zoom"],
        "ipopt.mu_strategy": "adaptive",
    }  # fmt: skip
    return ca.nlpsol("slide", "ipopt", problem, QUIET | exact)


def build_settle_planner(push, gains: dict) -> ca.Function:
    """
    Purpose:    After the slide: shoulder up, dead link calm.
    Input:      push from flat_arm. gains, tunable.mpc.settle.
    Output:     The solver. Unknowns: torques (steps) in N m, then the states after each step.
                Given: the state now and the wanted shoulder angle.
    Complexity: O(steps) to build.
    Hazards:    None.
    """
    steps, length = int(gains["steps_ahead"]), gains["step_s"]
    torques, states = ca.SX.sym("torques", steps), ca.SX.sym("states", FLAT, steps)
    start, goal = ca.SX.sym("start", FLAT), ca.SX.sym("goal")
    floor = np.radians(gains["lowest_shoulder_deg"])
    cost, rules, last = 0, [], start
    for k in range(steps):
        state, torque = states[:, k], torques[k]
        rules.append(_motion(push, last, state, torque, length))
        cost += gains["shoulder_cost"] * (state[0] - goal) ** 2
        cost += gains["shoulder_speed_cost"] * state[2] ** 2
        cost += gains["too_low_cost"] * ca.fmax(floor - state[0], 0) ** 2
        cost += gains["hang_cost"] * (state[0] + state[1] + np.pi / 2) ** 2
        cost += gains["swing_cost"] * (state[2] + state[3]) ** 2
        cost += gains["torque_cost"] * torque**2
        last = state
    problem = {
        "x": ca.vertcat(torques, ca.vec(states)), "p": ca.vertcat(start, goal), "f": cost,
        "g": ca.vertcat(*rules),
    }  # fmt: skip
    fast = {"ipopt.max_iter": 30, "ipopt.warm_start_init_point": "yes", "ipopt.tol": 1e-4}
    return ca.nlpsol("settle", "ipopt", problem, QUIET | fast)


def build_try(push, hand, steps: int) -> ca.Function:
    """
    Purpose:    Flies the arm through given torques, to see where a first guess ends up.
    Input:      push, hand from flat_arm. steps in one go.
    Output:     flight(state (4,), (torque; length of the step) (2, steps))
                -> states (4, steps), hands (2, steps).
    Complexity: O(steps) to evaluate.
    Hazards:    Rougher than the planner, so only good for guesses.
    """
    state, torque, length = ca.SX.sym("state", FLAT), ca.SX.sym("torque"), ca.SX.sym("length")
    accel = ca.SX.sym("accel", 2)
    needed = push(state[:2], state[2:], accel)
    inertia = ca.jacobian(needed, accel)
    left = ca.vertcat(torque, 0) - ca.substitute(needed, accel, ca.DM.zeros(2))
    speeds = state[2:] + length * ca.solve(inertia, left)
    after = ca.vertcat(state[:2] + length * speeds, speeds)
    one = ca.Function("one", [state, ca.vertcat(torque, length)], [after, hand(after[:2])])
    return one.mapaccum(steps)


class PlannedSlide:
    """The shoulder's torque after the snap: slide link 2 out along its old line, then settle."""

    def __init__(self, params: dict, needed: ca.Function, points: ca.Function):
        """
        Purpose:    Builds both planners.
        Input:      params dict. needed and points, see mpc.arm_equations.
        Output:     None.
        Complexity: About a second, once.
        Hazards:    KeyError if a setting is missing.
        """
        size, mine = params["fixed"]["arm"], params["tunable"]["mpc"]
        self.slide, self.calm = mine["slide"], mine["settle"]
        self.limit, self.full = size["max_torque_nm"], size["link2_length_m"]
        self.highest = size["shoulder_max_rad"] - self.slide["room_rad"]
        self.fastest = size["max_speed_rad_s"]
        self.steps = int(self.slide["steps"])
        push, self.hand = flat_arm(needed, points)
        self.solve_slide = build_slide_planner(push, self.hand, self.slide, self.limit)
        self.solve_settle = build_settle_planner(push, self.calm)
        self.finer = int(self.slide["guess_finer"])
        self.fly = build_try(push, self.hand, self.finer * self.steps)
        self.reset()

    def reset(self):
        """
        Purpose:    Forgets everything, for a new run.
        Input:      None.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self.line = self.lowest = self.plan = self.settled = None
        self.worst, self.next_solve, self.sliding = 0.0, 0.0, False
        self.stray_expected = np.inf

    def torque(self, state, time: float) -> float:
        """
        Purpose:    The shoulder's torque now.
        Input:      state (4,): shoulder and elbow angle rad, and their speeds rad/s. time s.
        Output:     float N m, within the limit.
        Complexity: One planning problem now and then, O(steps) in between.
        Hazards:    The first plan, at the snap, takes the longest.
        """
        if self.line is None:
            self._start(state, time)
        if self.sliding:
            slid = self._look(state)
            late = time - self.plan["start"] - self.plan["length"]
            # the last torque goes on for a moment, because the hand may still have a little to go
            if slid >= self.full or late >= self.slide["give_up_s"]:
                self.sliding, self.next_solve = False, time
            elif time >= self.next_solve:
                self._plan_the_rest(state, time)
        if self.sliding:
            at = (time + self.slide["arrives_s"] - self.plan["start"]) / self.plan["length"]
            return self.limit * float(np.interp(at * self.steps, self.grid, self.plan["torques"]))
        if time >= self.next_solve:
            self._settle(state, time)
        return self.held

    def _start(self, state, time):
        self.grid = np.arange(self.steps + 1.0)
        tip = state[0] + state[1]
        old_hand = np.asarray(self.hand(state[:2])).ravel()
        self.line = np.r_[old_hand, -np.cos(tip), -np.sin(tip)]
        self.lowest = state[0] - self.slide["dip_rad"]
        guesses = [self._guess(state, **guess) for guess in self.slide["guesses"].values()]
        # the guess that already does best usually works out; the others are for when it doesn't
        for guess in sorted(guesses, key=lambda guess: guess["cost"]):
            if self._solve(state, time, guess):
                self.sliding = True
                return
        self.next_solve = time

    def _look(self, state) -> float:
        # remembers the worst stray so far; gives the distance slid
        away = np.asarray(self.hand(state[:2])).ravel() - self.line[:2]
        slid = float(away @ self.line[2:])
        self.worst = max(self.worst, float(np.linalg.norm(away - max(slid, 0) * self.line[2:])))
        return slid

    def _guess(self, state, length_s, torques) -> dict:
        count = self.finer * self.steps
        shares = np.interp(self.grid / self.steps, np.linspace(0, 1, len(torques)), torques)
        middles = np.interp((np.arange(count) + 0.5) / self.finer, self.grid, shares)
        states, hands = self.fly(
            state, np.vstack([self.limit * middles, np.full(count, length_s / count)])
        )
        states, away = np.asarray(states).T, np.asarray(hands).T - self.line[:2]
        slid = away @ self.line[2:]
        stray = np.linalg.norm(away - np.maximum(slid, 0)[:, None] * self.line[2:], axis=1)
        # what happens after the full slide doesn't count
        done = np.argmax(slid >= self.full) + 1 if slid.max() >= self.full else count
        cost = stray[:done].max() + self.slide["unfinished_cost"] * max(self.full - slid.max(), 0)
        low, high = self.slide["length_shares"]
        return {
            "torques": shares, "states": states[self.finer - 1 :: self.finer], "length": length_s,
            "stray": stray.max(), "cost": cost, "room": (low * length_s, high * length_s),
        }  # fmt: skip

    def _solve(self, state, time, guess) -> bool:
        n = self.steps
        shoulder, speed = [self.lowest, self.highest], self.fastest
        low = np.tile([min(shoulder[0], state[0]), -np.inf, -speed, -speed], n)
        high = np.tile([shoulder[1], np.inf, speed, speed], n)
        exact, free = np.zeros(FLAT * n), np.full(n, np.inf)
        finish = self.full + self.slide["overshoot_m"]
        found = self.solve_slide(
            x0=np.r_[
                guess["torques"], guess["states"].ravel(), guess["stray"] ** 2, guess["length"]
            ],
            p=np.r_[state, self.line],
            lbx=np.r_[-np.ones(n + 1), low, self.worst**2, guess["room"][0]],
            ubx=np.r_[np.ones(n + 1), high, np.inf, guess["room"][1]],
            lbg=np.r_[exact, -free, finish],
            ubg=np.r_[exact, np.zeros(n), np.inf],
        )
        best = np.asarray(found["x"]).ravel()
        if not self.solve_slide.stats()["success"] or not np.isfinite(best).all():
            return False
        self.plan = {
            "torques": best[: n + 1], "states": best[n + 1 : -2].reshape(n, FLAT),
            "stray": float(np.sqrt(max(best[-2], 0))), "length": float(best[-1]), "start": time,
        }  # fmt: skip
        self.stray_expected = self.plan["stray"]
        self.next_solve = time + self.slide["solve_every_s"]
        return True

    def _plan_the_rest(self, state, time):
        # near the end the old plan is good enough, and there is little left to choose
        old, gone = self.plan, time - self.plan["start"]
        left = old["length"] - gone
        self.next_solve = time + self.slide["solve_every_s"]
        if left < self.slide["last_solve_s"]:
            return
        at = (gone + left * self.grid / self.steps) / old["length"] * self.steps
        known = np.vstack([state, old["states"]])
        states = np.array([np.interp(at[1:], self.grid, column) for column in known.T]).T
        low, high = self.slide["length_shares"]
        self._solve(state, time, {
            "torques": np.interp(at, self.grid, old["torques"]), "states": states, "length": left,
            "stray": max(old["stray"], self.worst), "room": (low * left, high * left),
        })  # fmt: skip

    def _settle(self, state, time):
        steps = int(self.calm["steps_ahead"])
        # count the dead link's angle from the way it hangs, whichever way round it went
        state = np.array(state)
        hanging = state[0] + state[1] + np.pi / 2
        state[1] -= 2 * np.pi * np.round(hanging / (2 * np.pi))
        if self.settled is None:
            self.settled = np.r_[np.zeros(steps), np.tile(state, steps)]
        free, exact = np.full(FLAT * steps, np.inf), np.zeros(FLAT * steps)
        top = np.r_[np.full(steps, self.limit), free]
        goal = np.radians(self.calm["target_shoulder_deg"])
        found = self.solve_settle(
            x0=self.settled, p=np.r_[state, goal], lbx=-top, ubx=top, lbg=exact, ubg=exact
        )
        best = np.asarray(found["x"]).ravel()
        # NEGATIVE SPACE
        if not np.isfinite(best).all():
            raise RuntimeError("MPC could not find a plan")
        self.settled, self.held = best, float(best[0])
        self.next_solve = time + self.calm["solve_every_s"]
