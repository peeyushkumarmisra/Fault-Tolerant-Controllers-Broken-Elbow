"""
practice.py
What:  Where RL practises: thousands of flat arms at once, in three lessons. Draw the 8, pull the
       dead link back along its own line, and calm the arm afterwards.
Core:  stray_cost, link_gap, clear_gap
Shell: ManyArms, Draw, Rescue, Calm (they hold the running arms)
"""

import gymnasium as gym
import numpy as np
from stable_baselines3.common.vec_env import VecEnv

from controllers.nn_smc.train_pull import Practice as Snaps
from controllers.nn_smc.train_pull import flat_arm, hang_weight
from controllers.rl.senses import (
    accelerate,
    feel_calm,
    feel_draw,
    feel_rescue,
    hand,
    measure,
    old_line,
    one_kilo,
    torque_for,
)  # fmt: skip
from controllers.shared.arm import PARAMS_FILE, still_arm_links
from controllers.shared.bridge import Run

SPEEDS = slice(2, 4)
FORWARD_UP = [0, 2]
TINY = 1e-9


def stray_cost(stray, rules: dict):
    """
    Purpose:    What a stray costs. The extra part makes the last centimetres matter too.
    Input:      stray (n,) m. rules, tunable.rl.rescue.
    Output:     (n,).
    Complexity: O(n).
    Hazards:    None.
    """
    return stray + rules["reward_fine"] * np.log1p(stray / rules["fine_m"])


def link_gap(a, b, c, d) -> np.ndarray:
    """
    Purpose:    Closest distance between many links and one still link. gap_between in
                evaluation/scores.py does the same for one pair.
    Input:      a, b (3, n) m, the ends of the links. c, d (3,) m, the ends of the still one.
    Output:     (n,) m, between the centre lines.
    Complexity: O(n).
    Hazards:    Links must not have zero length.
    """
    u, v, w = b - a, (d - c)[:, None], a - c[:, None]
    uu, uv, vv = (u * u).sum(axis=0), (u * v).sum(axis=0), (v * v).sum()
    uw, vw = (u * w).sum(axis=0), (v * w).sum(axis=0)
    s = np.clip((uv * vw - vv * uw) / np.maximum(uu * vv - uv * uv, TINY), 0, 1)
    t = np.clip((uv * s + vw) / vv, 0, 1)
    s = np.clip((uv * t - uw) / uu, 0, 1)
    return np.sqrt(((w + s * u - t * v) ** 2).sum(axis=0))


def clear_gap(state, arm, next_arm, thickness: float) -> np.ndarray:
    """
    Purpose:    How much air is left between the arm and the next arm in line.
    Input:      state (4, n). arm (7, n). next_arm (3, 3) m: shoulder, elbow, hand, seen from the
                own shoulder. thickness m of one link.
    Output:     (n,) m, below 0 = they touch.
    Complexity: O(n).
    Hazards:    None.
    """
    shoulder, elbow, tip = np.zeros((3, 3, state.shape[1]))
    elbow[FORWARD_UP] = arm[5] * np.stack([np.cos(state[0]), np.sin(state[0])])
    tip[FORWARD_UP] = hand(state, arm)
    pairs = [(a, b, *still) for a, b in ((elbow, tip), (shoulder, elbow))
             for still in (next_arm[1:], next_arm[:2])]  # fmt: skip
    return np.min([link_gap(*pair) for pair in pairs], axis=0) - thickness


class ManyArms(VecEnv):
    """Many flat arms side by side, in the form that Stable-Baselines3 practises with."""

    SENSES, ACTIONS = 1, 1

    def __init__(self, params: dict, name: str, seed: int, arms: int | None = None):
        """
        Purpose:    Prepares the arms. Every one starts right away.
        Input:      params dict. name of the lesson in tunable.rl. seed. arms, how many; by
                    default from params.
        Output:     None.
        Complexity: O(arms).
        Hazards:    Needs the C++ code to be built, for the figure 8.
        """
        self.gains, self.rules = params["tunable"]["rl"], params["tunable"]["rl"][name]
        self.fixed, self.random = params["fixed"], np.random.default_rng(seed)
        n = arms or int(self.rules["arms"])
        self.bare, self.gravity = flat_arm(params), self.fixed["arm"]["gravity_m_s2"]
        self.limit = self.fixed["arm"]["max_torque_nm"]
        self.state, self.arm = np.zeros((4, n)), np.repeat(self.bare[:, None], n, axis=1)
        self.kg, self.last = np.zeros(n), np.zeros((self.ACTIONS, n))
        self.age, self.held = np.zeros(n, dtype=int), np.zeros((2, n))
        senses = gym.spaces.Box(-np.inf, np.inf, (self.SENSES,), np.float32)
        super().__init__(n, senses, gym.spaces.Box(-1.0, 1.0, (self.ACTIONS,), np.float32))
        self.start(np.ones(n, dtype=bool))

    def hang(self, who, kg):
        """
        Purpose:    Gives some arms a hidden weight.
        Input:      who (n,) bool. kg, one per chosen arm.
        Output:     None.
        Complexity: O(arms).
        Hazards:    None.
        """
        self.kg[who], self.arm[:, who] = kg, hang_weight(self.bare, kg, self.gravity)

    def move(self, torque, length: float):
        """
        Purpose:    A small step for every arm (midpoint rule).
        Input:      torque (2, n) N m, cut at the limit. length s.
        Output:     None; changes self.state.
        Complexity: O(arms).
        Hazards:    None.
        """
        torque, half = np.clip(torque, -self.limit, self.limit), self.state.copy()
        half[:2] += length / 2 * self.state[SPEEDS]
        half[SPEEDS] += length / 2 * accelerate(self.state, torque, self.arm)
        self.state[SPEEDS] += length * accelerate(half, torque, self.arm)
        self.state[:2] += length * half[SPEEDS]

    def reset(self):
        """Purpose: every arm starts again. Output: (n, senses)."""
        self.start(np.ones(self.num_envs, dtype=bool))
        return self.feel()

    def step_async(self, actions):
        """Purpose: keeps the networks' choices, (n, actions), for step_wait."""
        self.action = np.clip(actions.T.astype(float), -1.0, 1.0)

    def step_wait(self):
        """
        Purpose:    One choice for every arm, and what it was worth.
        Input:      None; step_async came before.
        Output:     (n, senses), (n,) reward, (n,) bool finished, list of dicts.
        Complexity: O(arms x physics steps).
        Hazards:    Finished arms have already started again.
        """
        self.age += 1
        reward, over, cut_short = self.act()
        self.last, infos = self.action.copy(), [{} for _ in range(self.num_envs)]
        done = over | cut_short
        if done.any():
            felt = self.feel()
            for i in np.flatnonzero(done):
                infos[i] = {
                    "terminal_observation": felt[i],
                    "TimeLimit.truncated": bool(cut_short[i] and not over[i]),
                }
            self.start(done)
        return self.feel(), reward.astype(np.float32), done, infos

    def close(self):
        """Purpose: nothing to close; Stable-Baselines3 asks for it."""

    def get_attr(self, attr_name, indices=None):
        """Purpose: Stable-Baselines3 asks for it. Output: the same value for every arm."""
        return [getattr(self, attr_name, None)] * self.num_envs

    def set_attr(self, attr_name, value, indices=None):
        """Purpose: Stable-Baselines3 asks for it; all arms share their settings."""
        setattr(self, attr_name, value)

    def env_method(self, method_name, *args, indices=None, **kwargs):
        """Purpose: Stable-Baselines3 asks for it. Output: one result per arm."""
        return [getattr(self, method_name)(*args, **kwargs)] * self.num_envs

    def env_is_wrapped(self, wrapper_class, indices=None):
        """Purpose: Stable-Baselines3 asks for it; nothing is wrapped."""
        return [False] * self.num_envs


class Draw(ManyArms):
    """Lesson 1: follow the 8, both joints alive, with some hidden weight."""

    SENSES, ACTIONS = 23, 2

    def __init__(self, params: dict, seed: int, arms: int | None = None):
        """
        Purpose:    Prepares the 8.
        Input:      see ManyArms.
        Output:     None.
        Complexity: O(arms + length of the 8).
        Hazards:    Needs the C++ code to be built.
        """
        rules, fixed = params["tunable"]["rl"]["draw"], params["fixed"]
        self.length = rules["physics_step_s"]
        self.substeps = round(rules["control_step_s"] / self.length)
        self.longest = round(rules["lesson_s"] / rules["control_step_s"])
        run, timing = Run("none", PARAMS_FILE, ""), fixed["figure8"]
        end = timing["reach_s"] + timing["ramp_s"] + 2 * timing["loop_s"]
        times = np.arange(0.0, end, self.length)
        self.path = np.array([run.target(time)[:, 1:3] for time in times])
        n = arms or int(rules["arms"])
        self.place, self.noticed, self.summed = (
            np.zeros(n, dtype=int),
            np.zeros(n),
            np.zeros((2, n)),
        )
        self.extra = one_kilo(flat_arm(params), fixed["arm"]["gravity_m_s2"])[:, None]
        super().__init__(params, "draw", seed, arms)
        # arms that end at different times keep the practice varied
        self.age = self.random.integers(0, self.longest, n)

    def target(self) -> np.ndarray:
        """Purpose: where every arm should be now. Output: (3, 2, n), rad and s."""
        return self.path[self.place].transpose(1, 2, 0)

    def start(self, who):
        """
        Purpose:    Puts arms somewhere on the 8, a little off, with a hidden weight.
        Input:      who (n,) bool.
        Output:     None.
        Complexity: O(arms).
        Hazards:    Weights inside unseen_kg never come up, so tests there are honest.
        """
        n, random, rules = int(who.sum()), self.random, self.rules
        room = len(self.path) - self.longest * self.substeps - 1
        self.place[who] = random.integers(0, room, n)
        wide = 10 ** random.uniform(*np.log10(rules["start_noise_rad"]), n)
        target = self.target()[:, :, who]
        self.state[:2, who] = target[0] + wide * random.normal(size=(2, n))
        noise = rules["start_noise_speed"] * wide * random.normal(size=(2, n))
        self.state[SPEEDS, who] = target[1] + noise
        low, high = rules["unseen_kg"]
        kg = random.uniform(0.0, rules["heaviest_practice_kg"] - (high - low), n)
        kg = np.where(kg > low, kg + high - low, kg)
        kg[random.uniform(size=n) < rules["bare_share"]] = 0.0
        self.hang(who, kg)
        # sometimes the weight has not been noticed yet
        knows = np.where(random.uniform(size=n) < rules["bare_share"], random.uniform(size=n), 1.0)
        self.noticed[who] = kg * knows + rules["weigh_noise_kg"] * random.normal(size=n)
        self.summed[:, who], self.last[:, who], self.age[who] = 0.0, 0.0, 0
        self.held[:, who] = torque_for(*target, self.arm[:, who])

    def feel(self) -> np.ndarray:
        """Purpose: what every network feels now. Output: (n, 23)."""
        target = self.target()
        error, slower = target[0] - self.state[:2], target[1] - self.state[SPEEDS]
        load = torque_for(*target, self.extra)
        return feel_draw(error, slower, self.summed, self.noticed, load, target, self.last)

    def act(self):
        """
        Purpose:    Follows the 8 for one choice.
        Input:      None.
        Output:     (n,) reward, (n,) bool over (never), (n,) bool out of time.
        Complexity: O(arms x physics steps).
        Hazards:    None.
        """
        rules, bare = self.rules, self.bare[:, None]
        for _ in range(self.substeps):
            target = self.target()
            error, slower = target[0] - self.state[:2], target[1] - self.state[SPEEDS]
            self.summed += self.length * (error - self.summed / rules["forget_s"])
            wanted = target[2] + rules["spring"] * error + rules["brake"] * slower
            asked = torque_for(self.state[:2], self.state[SPEEDS], wanted, bare)
            # torque arrives a little late, as in the arena
            self.move(self.held, self.length)
            self.held = asked + rules["torque_nm"] * self.action
            self.place += 1
            self.noticed += (self.kg - self.noticed) * self.length / rules["notice_s"]
        miss = np.hypot(*(hand(self.state, self.arm) - hand(self.target()[0], self.arm)))
        scales = np.array(rules["miss_scales_m"])[:, None]
        reward = -(miss / (miss + scales)).mean(axis=0)
        reward -= rules["reward_smooth"] * np.abs(self.action - self.last).mean(axis=0)
        return reward, np.zeros(self.num_envs, dtype=bool), self.age >= self.longest


class Rescue(ManyArms):
    """Lesson 2: the elbow has just died. Slide the hand back along link 2's old line."""

    SENSES, ACTIONS = 15, 1
    KEPT = ("state", "arm", "line", "kg", "age", "stray", "slid", "furthest", "last", "lowest")

    def __init__(self, params: dict, seed: int, arms: int | None = None, warm: bool = True):
        """
        Purpose:    Prepares the snaps.
        Input:      see ManyArms. warm, False to start every arm exactly at the snap.
        Output:     None.
        Complexity: O(arms).
        Hazards:    Needs the C++ code to be built.
        """
        rules = params["tunable"]["rl"]["rescue"]
        n = arms or int(rules["arms"])
        self.longest = round(rules["longest_s"] / rules["control_step_s"])
        self.line, self.lowest = np.zeros((4, n)), np.zeros(n)
        self.stray, self.slid, self.furthest = np.zeros((3, n))
        self.params, self.warm, self.pool, self.used = params, False, None, 0
        self.snaps = Snaps(params, np.random.default_rng(seed))
        self.snaps.rules = self.snaps.rules | {"spot_share": rules["spot_share"]}
        super().__init__(params, "rescue", seed, arms)
        self.warm = warm

    def put(self, who, state, kg):
        """
        Purpose:    Lets the elbow of some arms die now.
        Input:      who (n,) bool. state (4, chosen). kg (chosen,).
        Output:     None.
        Complexity: O(arms).
        Hazards:    None.
        """
        self.state[:, who] = state
        self.hang(who, kg)
        self.line[:, who] = old_line(state, self.arm[:, who])
        self.lowest[who] = state[0] - self.gains["dip_rad"]
        for value in (self.stray, self.slid, self.furthest, self.age):
            value[who] = 0
        self.last[:, who] = 0.0

    def start(self, who):
        """
        Purpose:    Fresh snaps all around the 8. Some arms start in the middle of a slow, random
                    pull instead, so the network also gets to know the end of the way.
        Input:      who (n,) bool.
        Output:     None.
        Complexity: O(arms).
        Hazards:    None.
        """
        self.put(who, *self.snaps.snaps(int(who.sum())))
        if not self.warm:
            return
        chosen = np.flatnonzero(who)
        chosen = chosen[self.random.random(len(chosen)) < self.rules["midway_share"]]
        if self.pool is None or self.used > self.rules["pool_uses"]:
            self.pool, self.used = self.wander(), 0
        pick = self.random.integers(0, len(self.pool["kg"]), len(chosen))
        self.used += len(chosen)
        for name in self.KEPT:
            getattr(self, name)[..., chosen] = self.pool[name][..., pick]

    def wander(self) -> dict:
        """
        Purpose:    States in the middle of a pull. The shoulder simply moves to one or two random
                    angles, so no other controller teaches the network anything.
        Input:      None.
        Output:     dict: name in KEPT -> values, one per state.
        Complexity: O(pool_arms x longest rescue).
        Hazards:    None.
        """
        rules, random, n = self.rules, self.random, int(self.rules["pool_arms"])
        arms = Rescue(self.params, int(random.integers(2**30)), n, warm=False)
        first, room = arms.state[0].copy(), self.gains["highest_rad"] - arms.state[0]
        goals = first + room * random.random((2, n)) * np.sqrt(random.random(n))
        change, pace = random.uniform(*rules["pool_change_s"], n), random.uniform(
            *rules["pool_pace"], n
        )
        damping, wait = random.uniform(*rules["pool_damping"], n), random.uniform(-1, 1, n)
        wait = rules["pool_wait_s"] * np.maximum(wait, 0.0)
        drift = random.uniform(*rules["pool_drift_rad_s2"], n)
        alive, kept = np.ones(n, dtype=bool), []
        for step in range(self.longest - int(rules["pool_every"])):
            time = step * rules["control_step_s"]
            goal = np.where(time - wait < change, *goals)
            wanted = pace**2 * (goal - arms.state[0]) - 2 * damping * pace * arms.state[2]
            wanted = np.where(time < wait, drift, wanted)
            nothing = np.zeros((2, n))
            free = accelerate(arms.state, nothing, arms.arm)[0]
            nothing[0] = 1.0
            per_nm = accelerate(arms.state, nothing, arms.arm)[0] - free
            arms.step_async(((wanted - free) / per_nm / self.gains["torque_nm"])[:, None])
            _, _, done, _ = arms.step_wait()
            alive &= ~done
            if step % int(rules["pool_every"]) == 0:
                good = np.flatnonzero(alive & (random.random(n) < 1 / 2))
                kept.append({name: getattr(arms, name)[..., good].copy() for name in self.KEPT})
        return {name: np.concatenate([part[name] for part in kept], axis=-1) for name in self.KEPT}

    def feel(self) -> np.ndarray:
        """Purpose: what every network feels now. Output: (n, 15)."""
        share = self.age / self.longest
        return feel_rescue(
            self.state, self.line, self.stray, share, self.kg, self.last[0], self.arm
        )

    def act(self):
        """
        Purpose:    Pulls for one choice. The reward is the benchmark itself: every bit of new
                    worst stray costs, and getting link 2 back all the way pays.
        Input:      None.
        Output:     (n,) reward, (n,) bool over, (n,) bool out of time (never: the end is felt).
        Complexity: O(arms x physics steps).
        Hazards:    None.
        """
        rules, substeps = self.rules, int(self.rules["substeps"])
        length, goal = rules["control_step_s"] / substeps, self.arm[6] + rules["overshoot_m"]
        before, further = stray_cost(self.stray, rules), self.furthest.copy()
        outside = np.zeros(self.num_envs)
        for step in range(substeps):
            share = self.last if step == 0 else self.action
            torque = np.concatenate([self.gains["torque_nm"] * share, np.zeros_like(share)])
            self.move(torque, length)
            slid, stray = measure(self.state, self.line, self.arm)
            counts = self.slid < goal
            self.stray = np.where(counts, np.maximum(self.stray, stray), self.stray)
            room = np.maximum(
                self.state[0] - self.gains["highest_rad"], self.lowest - self.state[0]
            )
            outside = np.where(counts, np.maximum(outside, room), outside)
            self.slid = np.where(counts, slid, self.slid)
        self.furthest = np.maximum(self.furthest, np.minimum(self.slid, goal))
        back, late = self.slid >= goal, self.age >= self.longest
        broken = outside > rules["outside_rad"]
        power = rules["way_back_power"]
        reward = before - stray_cost(self.stray, rules)
        reward += rules["reward_back"] * (
            (self.furthest / goal) ** power - (further / goal) ** power
        )
        reward -= rules["reward_outside"] * outside
        reward -= rules["reward_unfinished"] * (late & ~back) + rules["reward_broken"] * broken
        return rules["reward_scale"] * reward, back | late | broken, np.zeros_like(back)


class Calm(ManyArms):
    """Lesson 3: link 2 is back. Stop its swinging and bring the shoulder up."""

    SENSES, ACTIONS = 16, 1

    def __init__(self, params: dict, seed: int, ends: dict, arms: int | None = None):
        """
        Purpose:    Prepares the starts.
        Input:      see ManyArms. ends: state (4, m), lowest (m,) rad and last (m,) action, where
                    the rescue network's own pulls ended.
        Output:     None.
        Complexity: O(arms).
        Hazards:    None.
        """
        rules, fixed = params["tunable"]["rl"]["calm"], params["fixed"]
        n = arms or int(rules["arms"])
        self.longest = round(rules["lesson_s"] / rules["control_step_s"])
        self.lowest, self.ends = np.zeros(n), ends
        up = np.array([0, 0, fixed["arm"]["block_height_m"] + fixed["arm"]["turret_height_m"]])
        self.next_arm = still_arm_links(params) - up
        self.thickness = 2 * fixed["arm"]["link_radius_m"]
        super().__init__(params, "calm", seed, arms)
        self.age = self.random.integers(0, self.longest, n)

    def gap(self, state) -> np.ndarray:
        """Purpose: air to the next arm. Input: state (4, n). Output: (n,) m."""
        arm = np.repeat(self.bare[:, None], state.shape[1], axis=1)
        return clear_gap(state, arm, self.next_arm, self.thickness)

    def start(self, who):
        """
        Purpose:    Starts where a rescue ended, more or less shaken up.
        Input:      who (n,) bool.
        Output:     None.
        Complexity: O(arms x tries until every start is free).
        Hazards:    None.
        """
        rules, random, todo = self.rules, self.random, np.flatnonzero(who)
        kg = random.uniform(0.0, rules["heaviest_kg"], len(todo))
        kg[random.uniform(size=len(todo)) < rules["bare_share"]] = 0.0
        self.hang(who, kg)
        self.age[who] = 0
        while len(todo):
            pick = random.integers(0, len(self.ends["last"]), len(todo))
            little = random.uniform(size=len(todo)) < rules["little_share"]
            wide = np.where(little, rules["little_noise"], 1.0)
            noise = np.array(rules["start_noise"])[:, None] * random.normal(size=(4, len(todo)))
            state, lowest = self.ends["state"][:, pick] + wide * noise, self.ends["lowest"][pick]
            self.state[:, todo], self.lowest[todo] = state, lowest
            self.last[0, todo] = self.ends["last"][pick]
            free = self.gap(state) > rules["start_gap_m"]
            free &= state[0] > lowest + rules["start_room_rad"]
            free &= state[0] < self.gains["highest_rad"] - rules["start_room_rad"]
            todo = todo[~free]

    def feel(self) -> np.ndarray:
        """Purpose: what every network feels now. Output: (n, 16)."""
        return feel_calm(self.state, self.kg, self.lowest, self.gains["highest_rad"], self.last[0])

    def act(self):
        """
        Purpose:    Calms for one choice.
        Input:      None.
        Output:     (n,) reward, (n,) bool hit something, (n,) bool out of time.
        Complexity: O(arms x physics steps).
        Hazards:    None.
        """
        rules, substeps = self.rules, int(self.rules["substeps"])
        for step in range(substeps):
            share = self.last if step == 0 else self.action
            torque = np.concatenate([self.gains["torque_nm"] * share, np.zeros_like(share)])
            self.move(torque, rules["control_step_s"] / substeps)
        state, highest = self.state, self.gains["highest_rad"]
        spin, off = state[2] + state[3], np.abs(state[0] - np.pi / 2)
        # how high link 2 would still swing, from its speed and its height
        swing = spin**2 * self.arm[1] / self.arm[4] + 2 * (1 + np.sin(state[0] + state[1]))
        wide, gap = np.sqrt(swing + TINY), self.gap(state)
        reward = -rules["reward_swing"] * wide - rules["reward_wide_swing"] * wide**2
        reward -= rules["reward_up"] * (off + off**2) + rules["reward_slow"] * np.abs(state[2])
        reward -= rules["reward_smooth"] * (self.action[0] - self.last[0]) ** 2
        near = np.clip(1 - gap / rules["near_gap_m"], 0, 1)
        near += np.clip(1 - (state[0] - self.lowest) / rules["near_room_rad"], 0, 1)
        hit = (gap < 0) | (state[0] > highest) | (state[0] < self.lowest)
        hit |= np.abs(spin) > rules["runaway_rad_s"]
        reward = rules["reward_scale"] * (reward - rules["reward_near"] * near)
        return reward - rules["reward_hit"] * hit, hit, self.age >= self.longest
