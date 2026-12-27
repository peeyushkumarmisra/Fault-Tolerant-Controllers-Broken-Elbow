"""
train_pull.py
What:  Trains the network that chooses NN-SMC's pull at the snap. A teacher works out the best
       pull for hundreds of snaps all around the 8, with all sorts of hidden weights, and the
       network learns them. All on a flat arm.
Core:  fly, decode, judge, seek, exam, PullNet.think, PullNet.lesson
Shell: Practice, teach, train, save, main (they read files, print, write pull_net.yaml)

python3 -m controllers.nn_smc.train_pull
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from controllers.shared.arm import PARAMS_FILE, Arm, load_params, load_urdf
from controllers.shared.bridge import Run

NET_FILE = Path(__file__).resolve().parent / "pull_net.yaml"
WAYS = ("short", "medium", "medium_loaded", "long", "long_loaded")  # kinds of pull
SENSES = 5  # shoulder, elbow, their speeds, and the hidden weight at the hand
# Adam's usual numbers: how much it remembers of the slopes, and of how much they wobble
DRIFT_MEMORY, WOBBLE_MEMORY, TINY = 0.9, 0.999, 1e-8
CM = 100


def flat_arm(params: dict) -> np.ndarray:
    """
    Purpose:    The same flat arm as shared/flat_arm.cpp, read off the full model.
    Input:      params dict.
    Output:     (7,): shoulder inertia, elbow inertia and coupling in kg m^2, the weight of link 1
                and of link 2 in N m, and both lengths in m.
    Complexity: O(1).
    Hazards:    Exact only while the base and the sideways elbow joint stand still.
    """
    arm, size = Arm(params, load_urdf(str(PARAMS_FILE))), params["fixed"]["arm"]
    straight, bent = arm.inertia(np.zeros(4)), arm.inertia([0.0, 0.0, np.pi / 2, 0.0])
    weight = arm.bias(np.zeros(4), np.zeros(4))
    lengths = size["link1_length_m"], size["link2_length_m"]
    coupling = straight[1, 2] - straight[2, 2]
    return np.array(
        [bent[1, 1], straight[2, 2], coupling, weight[1] - weight[2], weight[2], *lengths]
    )


def accelerate(now, wanted, arm, limit: float):
    """
    Purpose:    Speeding up of many flat arms at once, with a dead elbow, when the controller
                asks for a shoulder acceleration and the motor gives what it can.
    Input:      now (4, n): shoulder, elbow rad, their speeds rad/s. wanted (n,) rad/s^2.
                arm (7, n), see flat_arm, with the hidden weight already added. limit N m.
    Output:     (2, n) rad/s^2.
    Complexity: O(n).
    Hazards:    None.
    """
    shoulder_inertia, elbow_inertia, coupling, weight1, weight2 = arm[:5]
    shoulder, elbow, shoulder_speed, elbow_speed = now
    coupled, swing = coupling * np.cos(elbow), coupling * np.sin(elbow)
    a, b = shoulder_inertia + 2 * coupled, elbow_inertia + coupled
    load = weight2 * np.cos(shoulder + elbow)
    push = swing * elbow_speed * (2 * shoulder_speed + elbow_speed)
    push -= load + weight1 * np.cos(shoulder)
    pull = -load - swing * shoulder_speed**2
    scale = a * elbow_inertia - b * b
    torque = (wanted * scale + b * pull) / elbow_inertia - push
    push += np.clip(torque, -limit, limit)
    return np.stack([elbow_inertia * push - b * pull, a * pull - b * push]) / scale


def hang_weight(arm, kg, gravity: float) -> np.ndarray:
    """
    Purpose:    Flat arms with a hidden weight at the hand.
    Input:      arm (7,), see flat_arm. kg (n,). gravity m/s^2.
    Output:     (7, n).
    Complexity: O(n).
    Hazards:    None.
    """
    out = np.repeat(arm[:, None], len(kg), axis=1)
    link1, link2 = arm[5:]
    out[0] += kg * (link1**2 + link2**2)
    out[1] += kg * link2**2
    out[2] += kg * link1 * link2
    out[3] += kg * gravity * link1
    out[4] += kg * gravity * link2
    return out


def fly(start, pulls, gaps, arm, rules: dict) -> np.ndarray:
    """
    Purpose:    How good each pull is: the benchmark, plus penalties.
    Input:      start (4, n), the snap. pulls (n, knots) rad/s^2, wanted shoulder accelerations,
                straight lines in between. gaps (n,) s between two of them. arm (7, n).
                rules, the pull and training numbers of tunable.nn_smc, plus limit_nm N m and
                highest_rad.
    Output:     (n,) m: worst stray of the hand, plus penalties for not getting back all the way
                and for a shoulder that leaves its room.
    Complexity: O(steps x n).
    Hazards:    Few steps make it fast, but a little inexact.
    """
    steps, (link1, link2) = int(rules["steps"]), arm[5:]
    last = pulls.shape[1] - 1
    now, dt = start.copy(), gaps * last / steps
    old = link1 * np.cos(now[0]) + link2 * np.cos(now[0] + now[1])
    old_up = link1 * np.sin(now[0]) + link2 * np.sin(now[0] + now[1])
    along, along_up = -np.cos(now[0] + now[1]), -np.sin(now[0] + now[1])
    lowest, highest = now[0] - rules["dip_rad"], rules["highest_rad"]
    goal = link2 + rules["overshoot_m"]
    stray, furthest, outside = np.zeros((3, len(gaps)))
    for step in range(steps):
        place = (step + 0.5) * last / steps
        before = min(int(place), last - 1)
        wanted = pulls[:, before] + (place - before) * (pulls[:, before + 1] - pulls[:, before])
        # midpoint rule: feel the push half a step ahead
        half = now.copy()
        half[:2] += dt / 2 * now[2:]
        half[2:] += dt / 2 * accelerate(now, wanted, arm, rules["limit_nm"])
        now[2:] += dt * accelerate(half, wanted, arm, rules["limit_nm"])
        now[:2] += dt * half[2:]
        tip = now[0] + now[1]
        away = link1 * np.cos(now[0]) + link2 * np.cos(tip) - old
        away_up = link1 * np.sin(now[0]) + link2 * np.sin(tip) - old_up
        slid = away * along + away_up * along_up
        back = np.maximum(slid, 0.0)
        gap = np.hypot(away - back * along, away_up - back * along_up)
        # once the hand is back, nothing counts any more
        counts = furthest < goal
        stray = np.where(counts, np.maximum(stray, gap), stray)
        room = np.maximum(now[0] - highest, lowest - now[0])
        outside = np.where(counts, np.maximum(outside, room), outside)
        furthest = np.where(counts, slid, furthest)
    left = np.maximum(goal - furthest, 0.0)
    return stray + rules["unfinished_cost"] * left + rules["outside_cost"] * outside


def decode(answer, usual, reach, gap_reach: float):
    """
    Purpose:    Turns the network's answer into a pull. NnSmc's PullNet does the same in C++.
    Input:      answer (n, knots + 1). usual (n, knots + 1), the first pulls: accelerations
                rad/s^2, then the gap between two of them, s. reach (n,) rad/s^2, how far an
                answer of 1 moves the accelerations. gap_reach, how far the gap can change: 0.3
                is about a third longer or shorter.
    Output:     (n, knots) rad/s^2, and (n,) s.
    Complexity: O(n x knots).
    Hazards:    None.
    """
    pulls = usual[:, :-1] + reach[:, None] * answer[:, :-1]
    return pulls, usual[:, -1] * np.exp(gap_reach * np.tanh(answer[:, -1]))


class PullNet:
    """A small network: two hidden layers in, one answer per kind of pull out."""

    def __init__(self, neurons: int, shape: tuple, middle, spread, random):
        """
        Purpose:    A fresh network that starts out with the first pulls.
        Input:      neurons per hidden layer. shape: kinds of pull, numbers per answer.
                    middle, spread (5,), to bring every input to about -1 to 1. random generator.
        Output:     None.
        Complexity: O(neurons^2).
        Hazards:    None.
        """
        self.middle, self.spread, self.shape = middle, spread, shape
        sizes = [SENSES, neurons, neurons, int(np.prod(shape))]
        pairs = list(zip(sizes[1:], sizes[:-1], strict=True))
        self.weights = [random.normal(size=pair) / np.sqrt(pair[1]) for pair in pairs]
        self.weights[-1] *= 0.1
        self.offsets = [np.zeros(size) for size in sizes[1:]]

    def think(self, senses) -> tuple[np.ndarray, list]:
        """
        Purpose:    Senses in, answers out.
        Input:      senses (n, 5).
        Output:     (n, ways, knots + 1), and what each layer felt, for lesson.
        Complexity: O(n x neurons^2).
        Hazards:    None.
        """
        felt = [(senses - self.middle) / self.spread]
        for weight, offset in zip(self.weights[:-1], self.offsets[:-1], strict=True):
            felt.append(np.tanh(felt[-1] @ weight.T + offset))
        answer = felt[-1] @ self.weights[-1].T + self.offsets[-1]
        return answer.reshape(-1, *self.shape), felt

    def lesson(self, felt, blame) -> list:
        """
        Purpose:    How each number in the network should change (backpropagation).
        Input:      felt, from think. blame (n, ways, knots + 1), slope of the cost per answer.
        Output:     list of slopes: all weights, then all offsets.
        Complexity: As think.
        Hazards:    None.
        """
        blame = blame.reshape(len(blame), -1)
        weights, offsets = [], []
        for layer in reversed(range(len(self.weights))):
            weights.insert(0, blame.T @ felt[layer] / len(blame))
            offsets.insert(0, blame.mean(axis=0))
            blame = (blame @ self.weights[layer]) * (1 - felt[layer] ** 2)
        return weights + offsets


class Practice:
    """Makes up snaps: somewhere on the 8, with some hidden weight."""

    def __init__(self, params: dict, random):
        """
        Purpose:    Prepares the arm and the 8.
        Input:      params dict. random generator.
        Output:     None.
        Complexity: O(turns).
        Hazards:    Needs the C++ code to be built, for the figure 8.
        """
        self.rules, self.random = params["tunable"]["nn_smc"]["training"], random
        self.gravity, self.arm = params["fixed"]["arm"]["gravity_m_s2"], flat_arm(params)
        run, loop = Run("none", PARAMS_FILE, ""), params["fixed"]["figure8"]["loop_s"]
        first = run.snap_time("edge")
        self.turns = np.linspace(0.0, 1.0, 1001)
        self.states = np.array([run.target(first + loop * turn)[:2, 1:3] for turn in self.turns])
        self.states = self.states.reshape(-1, 4)
        snap = params["fixed"]["snap"]
        self.spots = np.array([snap[f"{name}_turn"] for name in ("edge", "crossing", "centre")])

    def at(self, turn) -> np.ndarray:
        """
        Purpose:    Where the arm is if the elbow dies there.
        Input:      turn (n,), share of a loop, 0 to 1.
        Output:     (4, n) rad and rad/s: shoulder, elbow, their speeds.
        Complexity: O(n log turns).
        Hazards:    Between two known places it draws a straight line.
        """
        return np.array([np.interp(turn, self.turns, column) for column in self.states.T])

    def snaps(self, n: int) -> tuple[np.ndarray, np.ndarray]:
        """
        Purpose:    A fresh set of snaps to practise on.
        Input:      n, how many.
        Output:     (4, n) rad and rad/s: shoulder, elbow, their speeds. (n,) kg hidden weight.
        Complexity: O(n).
        Hazards:    Weights inside unseen_kg never come up, so tests there are honest.
        """
        rules, random = self.rules, self.random
        turn = random.uniform(size=n)
        near = random.choice(self.spots, n) + rules["spot_spread_turn"] * random.normal(size=n)
        turn = np.where(random.uniform(size=n) < rules["spot_share"], near, turn) % 1.0
        state = self.at(turn)
        noise = np.array([rules["angle_noise_rad"]] * 2 + [rules["speed_noise_rad_s"]] * 2)
        state += noise[:, None] * random.normal(size=(4, n))
        low, high = rules["unseen_kg"]
        most = rules["heaviest_kg"]
        kg = random.uniform(0.0, most - (high - low), n)
        kg = np.where(kg > low, kg + high - low, kg)
        bare = random.uniform(size=n) < rules["bare_share"]
        return state, np.where(bare, rules["bare_noise_kg"] * random.normal(size=n), kg)


def first_pulls(rules: dict) -> tuple[np.ndarray, np.ndarray]:
    """
    Purpose:    The pulls that the network starts from and then learns to change.
    Input:      rules, tunable.nn_smc.pull.
    Output:     (ways, knots + 1), accelerations rad/s^2 and gap s, and (ways,) rad/s^2, how far
                an answer of 1 moves them.
    Complexity: O(ways x knots).
    Hazards:    The order must be the one NnSmc uses.
    """
    ways = [rules[name] for name in WAYS]
    usual = np.array([[*way["accels_rad_s2"], way["gap_s"]] for way in ways])
    return usual, np.array([way["first_spread_rad_s2"] for way in ways])


class Adam:
    """Turns slopes into steps for all numbers of the network, the usual way."""

    def __init__(self, net: PullNet):
        """
        Purpose:    Starts with no memory.
        Input:      net, whose numbers it will change in place.
        Output:     None.
        Complexity: O(size of the network).
        Hazards:    None.
        """
        self.numbers, self.count = net.weights + net.offsets, 0
        self.drift, self.wobble = [[np.zeros_like(x) for x in self.numbers] for _ in range(2)]

    def step(self, lesson: list, rate: float):
        """
        Purpose:    One correction of the network.
        Input:      lesson, from PullNet.lesson. rate, about how far each number moves.
        Output:     None.
        Complexity: O(size of the network).
        Hazards:    A high rate makes it jump past the best numbers.
        """
        self.count += 1
        for number, drift, wobble, slope in zip(
            self.numbers, self.drift, self.wobble, lesson, strict=True
        ):
            drift += (1 - DRIFT_MEMORY) * (slope - drift)
            wobble += (1 - WOBBLE_MEMORY) * (slope**2 - wobble)
            fair_drift = drift / (1 - DRIFT_MEMORY**self.count)
            fair_wobble = wobble / (1 - WOBBLE_MEMORY**self.count)
            number -= rate * fair_drift / (np.sqrt(fair_wobble) + TINY)


class Lessons:
    """A fixed set of snaps, all around the 8 and with all weights, to work out the answers for."""

    def __init__(self, practice: Practice):
        """
        Purpose:    Lays out the grid: places on the 8 times weights.
        Input:      practice.
        Output:     None.
        Complexity: O(places x weights).
        Hazards:    None.
        """
        rules = practice.rules
        near = (
            practice.spots[:, None] + np.outer([-1, 1], rules["lesson_near_turns"]).ravel()
        ) % 1
        places = np.arange(0.0, 1.0, 1.0 / rules["lesson_places"])
        places = np.unique(np.round(np.r_[places, practice.spots, near.ravel()], 6))
        weights = np.array(rules["lesson_kg"])
        self.kg = np.tile(weights, len(places))
        self.state = practice.at(np.repeat(places, len(weights)))
        self.arm = hang_weight(practice.arm, self.kg, practice.gravity)
        self.senses = np.vstack([self.state, self.kg]).T
        # the snaps just before and after, and the next weights: their answers are good hints
        spot = np.arange(len(self.kg)).reshape(len(places), len(weights))
        sides = np.pad(spot, ((0, 0), (1, 1)), mode="edge")
        beside = [np.roll(spot, 1, 0), np.roll(spot, -1, 0), sides[:, :-2], sides[:, 2:]]
        self.beside = np.stack([part.ravel() for part in beside], axis=1)


def judge(answers, ways, state, arm, first, rules: dict) -> np.ndarray:
    """
    Purpose:    How good each answer is, see fly.
    Input:      answers (m, knots + 1). ways (m,) int, the kind of pull each one belongs to.
                state (4, m). arm (7, m). first, from first_pulls. rules, see fly.
    Output:     (m,) m.
    Complexity: As fly.
    Hazards:    None.
    """
    usual, reach = first
    return fly(state, *decode(answers, usual[ways], reach[ways], rules["gap_reach"]), arm, rules)


def seek(lessons: Lessons, way: int, answers, said, use, plan: dict, first, rules: dict, seed):
    """
    Purpose:    Works out good answers for one kind of pull: tries many around the best so far,
                and what worked beside it, and averages the best ones (cross-entropy search).
    Input:      lessons. way, the kind of pull. answers (n, parts), the best so far. said
                (n, parts), what the network says. use (n,) bool, which snaps to work on.
                plan: spreads, tries_rounds, stay_close m, the price of being 1 away from said,
                because the network can only learn answers that change smoothly. first, rules,
                see judge. seed.
    Output:     (n, parts), and (n,) m, how good they are; infinite where use is False.
    Complexity: O(spreads x rounds x tries x snaps x steps).
    Hazards:    None.
    """
    random = np.random.default_rng(seed)
    snaps, tries, kept = np.flatnonzero(use), int(rules["lesson_tries"]), int(rules["lesson_kept"])
    n, parts, row = len(snaps), answers.shape[1], np.arange(len(snaps))
    answers, price = answers.copy(), np.full(len(answers), np.inf)

    def cost(options):
        case = np.repeat(snaps, options.shape[1])
        flat = options.reshape(-1, parts)
        kinds = np.full(len(flat), way)
        found = judge(flat, kinds, lessons.state[:, case], lessons.arm[:, case], first, rules)
        far = ((options - said[snaps][:, None]) ** 2).mean(axis=2)
        return found.reshape(n, -1) + plan["stay_close"] * far

    for spread in plan["spreads"]:
        middle, wide = answers[snaps].copy(), np.full((n, parts), spread)
        for _ in range(int(plan["tries_rounds"])):
            options = middle[:, None] + wide[:, None] * random.normal(size=(n, tries, parts))
            options[:, 0], options[:, 1] = answers[snaps], said[snaps]
            hints = lessons.beside[snaps]
            options[:, 2 : 2 + hints.shape[1]] = answers[hints]
            costs = cost(options)
            order = np.argsort(costs, axis=1)[:, :kept]
            top = np.take_along_axis(options, order[:, :, None], axis=1)
            answers[snaps], price[snaps] = top[:, 0], costs[row, order[:, 0]]
            middle = top.mean(axis=1)
            wide = np.maximum(top.std(axis=1), rules["lesson_finest"] * spread)
    price[snaps] -= plan["stay_close"] * ((answers[snaps] - said[snaps]) ** 2).mean(axis=1)
    return answers, price


def teach(net: PullNet, practice: Practice, first, rules: dict, seed: int, turns: int):
    """
    Purpose:    Teacher and network take turns: the teacher works out good answers close to what
                the network says, and the network learns them.
    Input:      net, changed in place. practice. first, rules, see judge. seed. turns, how many.
    Output:     None.
    Complexity: O(turns x kinds of pull x seek); the kinds run side by side.
    Hazards:    None.
    """
    lessons, adam = Lessons(practice), Adam(net)
    n, (ways, parts) = len(lessons.kg), net.shape
    answers, price = np.zeros((n, ways, parts)), np.zeros((n, ways))
    said = answers
    with ProcessPoolExecutor() as pool:
        for turn in range(turns + 1):
            plan = rules["later_lessons"] if turn else rules["first_lesson"]
            use = price < price.min(axis=1, keepdims=True) + rules["lesson_hopeless_m"]
            jobs = [
                pool.submit(
                    seek, lessons, way, answers[:, way], said[:, way], use[:, way], plan, first,
                    rules, [seed, turn, way],
                )
                for way in range(ways)
            ]  # fmt: skip
            for way, job in enumerate(jobs):
                answers[:, way], price[:, way] = job.result()
            best = price.min(axis=1, keepdims=True)
            matters = np.exp(-(price - best) / rules["lesson_matters_m"])[:, :, None]
            rounds = int(plan["learning_rounds"])
            for count in range(rounds):
                rate = rules["lesson_rate"] * (1 - turn / (turns + 1)) * (1 - count / rounds)
                guess, felt = net.think(lessons.senses)
                adam.step(net.lesson(felt, matters * (guess - answers)), rate)
            said, _ = net.think(lessons.senses)
            costs = [
                judge(said[:, way], np.full(n, way), lessons.state, lessons.arm, first, rules)
                for way in range(ways)
            ]
            got = np.min(costs, axis=0).mean()
            print(f"lesson {turn}: teacher {CM * best.mean():.2f} cm, network {CM * got:.2f} cm")


def exam(net: PullNet, practice: Practice, first, rules: dict, snaps: int) -> float:
    """
    Purpose:    How good the network's own pulls are on fresh snaps it never saw.
    Input:      net. practice. first, rules, see judge. snaps, how many.
    Output:     float m, the average cost of the best pull it offers.
    Complexity: O(snaps x kinds of pull x steps).
    Hazards:    None.
    """
    state, kg = practice.snaps(snaps)
    arm = hang_weight(practice.arm, kg, practice.gravity)
    said, _ = net.think(np.vstack([state, kg]).T)
    costs = [
        judge(said[:, way], np.full(snaps, way), state, arm, first, rules)
        for way in range(net.shape[0])
    ]
    return float(np.min(costs, axis=0).mean())


def train(params: dict, seed: int, turns: int) -> PullNet:
    """
    Purpose:    The whole training.
    Input:      params dict. seed. turns, see teach.
    Output:     PullNet.
    Complexity: See teach; about 5 minutes on four cores.
    Hazards:    None.
    """
    tunable, size = params["tunable"]["nn_smc"], params["fixed"]["arm"]
    rules = {**tunable["pull"], **tunable["training"], "limit_nm": size["max_torque_nm"]}
    rules["highest_rad"] = size["shoulder_max_rad"] - rules["room_rad"]
    random, first = np.random.default_rng(seed), first_pulls(rules)
    practice = Practice(params, random)
    state, kg = practice.snaps(int(rules["snaps_to_scale"]))
    senses = np.vstack([state, kg]).T
    middle, spread = senses.mean(axis=0), senses.std(axis=0)
    net = PullNet(int(rules["neurons"]), first[0].shape, middle, spread, random)
    teach(net, practice, first, rules, seed, turns)
    result = exam(net, practice, first, rules, int(rules["exam_snaps"]))
    print(f"exam: {CM * result:.2f} cm on snaps it never saw")
    return net


def save(net: PullNet, params: dict, file=NET_FILE):
    """
    Purpose:    Writes the network where the C++ controller finds it.
    Input:      net, from train. params it was trained with. file.
    Output:     None.
    Complexity: O(size of the network).
    Hazards:    Overwrites the old network.
    """
    usual, reach = first_pulls(params["tunable"]["nn_smc"]["pull"])
    rules = params["tunable"]["nn_smc"]["training"]
    out = {
        "limit_nm": params["fixed"]["arm"]["max_torque_nm"],
        "neurons": len(net.offsets[0]), "gap_reach": rules["gap_reach"],
        "heaviest_kg": rules["heaviest_kg"],
        "middle": net.middle, "spread": net.spread, "first_pulls": usual.ravel(), "reach": reach,
    }  # fmt: skip
    for i, (weight, offset) in enumerate(zip(net.weights, net.offsets, strict=True), 1):
        out |= {f"weights_{i}": weight.ravel(), f"offsets_{i}": offset}
    lines = ["# pull_net.yaml: the trained network that chooses NN-SMC's pull at the snap."]
    lines.append("# Written by train_pull.py: don't edit it by hand. Weights go row by row.")
    for name, value in out.items():
        lines.append(f"{name}: {np.asarray(value).tolist()}")
    Path(file).write_text("\n".join(lines) + "\n")


def main():
    """
    Purpose:    Trains from the command line.
    Input:      None; reads the command line.
    Output:     None.
    Complexity: See train.
    Hazards:    Overwrites pull_net.yaml, so the scores change.
    """
    parser = argparse.ArgumentParser(description="Train the network that chooses the pull")
    parser.add_argument("--file", type=Path, default=NET_FILE)
    parser.add_argument("--seed", type=int, default=None, help="default: from params.yaml")
    choice = parser.parse_args()
    params = load_params()
    rules, seed = params["tunable"]["nn_smc"]["training"], choice.seed
    seed = params["fixed"]["seeds"]["nn_smc"] if seed is None else seed
    net = train(params, seed, int(rules["lesson_turns"]))
    save(net, params, choice.file)
    print(f"saved {choice.file}")


if __name__ == "__main__":
    main()
