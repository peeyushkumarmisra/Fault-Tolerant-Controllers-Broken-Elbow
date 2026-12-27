"""
train_rl.py
What:  Trains RL's three networks by practice alone, one lesson after the other: draw, rescue and
       calm. This is RL's version of tuning.
Core:  fly_rescue
Shell: Coach, learn, exam, find_ends, save_net, train, main (they print and write policy.npz)

python3 -m controllers.rl.train_rl                    all three lessons
python3 -m controllers.rl.train_rl --lesson rescue    one lesson again
"""

import argparse
import time as clock
from pathlib import Path

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback

from controllers.nn_smc.train_pull import Practice as Snaps
from controllers.rl.practice import Calm, Draw, Rescue
from controllers.rl.senses import LAYERS, NET_FILE, NETS, load_nets, think
from controllers.shared.arm import load_params

CM, MM, MILLION, MINUTE = 100, 1000, 1e6, 60


def fly_rescue(net: list, params: dict, state, kg) -> Rescue:
    """
    Purpose:    One pull per snap with a network, without any noise, on the flat arm.
    Input:      net, from load_nets. params dict. state (4, n) at the snap. kg (n,) hidden weight.
    Output:     The arms as they were when each one finished: stray, slid, state, lowest, last.
    Complexity: O(n x longest rescue).
    Hazards:    Arms that never got back have slid less than the length of link 2.
    """
    arms = Rescue(params, 0, len(kg), warm=False)
    arms.put(np.ones(len(kg), dtype=bool), state, kg)
    ended, frozen = np.zeros(len(kg), dtype=bool), {}
    # finished arms must stay as they are
    arms.start = lambda who: None
    for _ in range(arms.longest):
        arms.step_async(think(net, arms.feel()))
        _, _, done, _ = arms.step_wait()
        for name in ("state", "stray", "slid", "lowest", "last"):
            now = getattr(arms, name)
            kept = frozen.setdefault(name, now.copy())
            kept[..., ~ended] = now[..., ~ended]
        ended |= done
    for name, values in frozen.items():
        setattr(arms, name, values)
    return arms


def policy_layers(model) -> list:
    """
    Purpose:    The part of a trained model that the controller needs.
    Input:      model, Stable-Baselines3 PPO.
    Output:     list of (weights, offsets), as load_nets gives it.
    Complexity: O(network size).
    Hazards:    None.
    """
    hidden = [part for part in model.policy.mlp_extractor.policy_net if hasattr(part, "weight")]
    parts = [*hidden, model.policy.action_net]
    return [
        (part.weight.detach().numpy().astype(float), part.bias.detach().numpy().astype(float))
        for part in parts
    ]


def exam(name: str, net: list, params: dict, ends: dict | None = None) -> tuple[float, str]:
    """
    Purpose:    How good a network is now, without its practice noise.
    Input:      name of the lesson. net, from policy_layers. params dict. ends, from find_ends,
                only for calm.
    Output:     float, smaller is better, and one line to print.
    Complexity: O(arms x lesson).
    Hazards:    On the flat arm. The real score comes from evaluation.retrace.
    """
    rules, seed = params["tunable"]["rl"], params["fixed"]["seeds"]["rl"]
    if name == "rescue":
        snaps = Snaps(params, np.random.default_rng(seed))
        around, weights = snaps.snaps(int(rules["exam_arms"]))
        state = np.hstack([snaps.at(snaps.spots), around])
        arms = fly_rescue(net, params, state, np.r_[np.zeros(len(snaps.spots)), weights])
        back = arms.slid >= params["fixed"]["arm"]["link2_length_m"]
        spots, others = np.split(CM * arms.stray + CM * ~back, [len(snaps.spots)])
        row = " / ".join(f"{stray:.1f}" for stray in spots)
        # what counts is the three snap points, a little the rest of the 8
        grade = spots.mean() + rules["exam_share"] * others.mean()
        lost = int((~back).sum())
        return grade, f"stray {row}, average {spots.mean():.2f} cm; {lost} not back"
    if name == "draw":
        arms = Draw(params, seed, int(rules["exam_arms"]))
    else:
        arms = Calm(params, seed, ends, int(rules["exam_arms"]))
    arms.reset()
    total, hits = 0.0, 0
    for _ in range(arms.longest):
        arms.step_async(think(net, arms.feel()))
        _, reward, done, infos = arms.step_wait()
        total += float(reward.mean())
        hits += sum(not infos[i]["TimeLimit.truncated"] for i in np.flatnonzero(done))
    return -total, f"reward {total:.3f}, {hits} of {arms.num_envs} hit something"


class Coach(BaseCallback):
    """Lowers the noise during a stage, holds exams and keeps the best network."""

    def __init__(self, name: str, params: dict, stage: dict, report, best=None, ends=None):
        """
        Purpose:    Prepares one stage.
        Input:      name of the lesson. params. stage, from params. report, where to print.
                    best, (grade, net) of earlier stages. ends, from find_ends.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        super().__init__()
        self.name, self.params, self.stage, self.report = name, params, stage, report
        self.best, self.ends = best or (np.inf, None), ends
        self.rounds, self.since = 0, clock.time()

    def _on_step(self) -> bool:
        return True

    def _on_rollout_start(self):
        share = 1 - self.model._current_progress_remaining
        first, last = self.stage["noise"]
        with torch.no_grad():
            self.model.policy.log_std.fill_(np.log(first) + share * np.log(last / first))
        if self.rounds % int(self.params["tunable"]["rl"]["exam_every"]) == 0:
            self.hold_exam()
        self.rounds += 1

    def _on_training_end(self):
        self.hold_exam()

    def hold_exam(self):
        """Purpose: grades the network, prints one line and keeps it if it is the best so far."""
        net = policy_layers(self.model)
        grade, line = exam(self.name, net, self.params, self.ends)
        if grade < self.best[0]:
            self.best = (grade, net)
        done = self.model.num_timesteps / MILLION
        spent = (clock.time() - self.since) / MINUTE
        self.report(f"{self.name} {spent:5.1f} min {done:6.1f} M choices: {line}")


def learn(name: str, practice, params: dict, seed: int, report, keep) -> list:
    """
    Purpose:    One lesson from zero, in stages: loud noise finds a way, quiet noise polishes it.
    Input:      name of the lesson. practice, its arms. params. seed. report, where to print.
                keep, gets the best network after every stage, so little is lost if you stop it.
    Output:     The best network, as policy_layers gives it.
    Complexity: O(steps of all stages).
    Hazards:    None.
    """
    rules, model, best = params["tunable"]["rl"][name], None, None
    for stage in rules["stages"]:
        fast = stage["learning_rate"]
        settings = {
            "learning_rate": lambda left, fast=fast: fast * max(left, rules["slowest_share"]),
            "n_steps": int(rules["steps_per_update"]),
            "batch_size": int(rules["batch_size"]),
            "n_epochs": int(rules["repeats"]),
            "gamma": rules["discount"],
            "gae_lambda": rules["trace"],
            "policy_kwargs": {"net_arch": [int(rules["neurons"])] * (LAYERS - 1)},
        }
        old, model = model, PPO("MlpPolicy", practice, seed=seed, device="cpu", **settings)
        if old is None:
            # start out almost doing nothing
            with torch.no_grad():
                model.policy.action_net.weight.mul_(rules["first_answers"])
        else:
            model.policy.load_state_dict(old.policy.state_dict())
            load_layers(model, best[1])
        coach = Coach(name, params, stage, report, best, getattr(practice, "ends", None))
        model.learn(int(stage["million_steps"] * MILLION), callback=coach)
        best = coach.best
        keep(best[1])
    return best[1]


def load_layers(model, net: list):
    """Purpose: puts a kept network back into a model. Input: model, net from policy_layers."""
    hidden = [part for part in model.policy.mlp_extractor.policy_net if hasattr(part, "weight")]
    with torch.no_grad():
        for part, (weights, offsets) in zip([*hidden, model.policy.action_net], net, strict=True):
            part.weight.copy_(torch.as_tensor(weights))
            part.bias.copy_(torch.as_tensor(offsets))


def find_ends(net: list, params: dict, seed: int) -> dict:
    """
    Purpose:    Where the rescue network leaves the arm: that is where the calming starts.
    Input:      net, the trained rescue network. params. seed.
    Output:     dict: state (4, m), lowest (m,) rad, last (m,) action.
    Complexity: O(arms x longest rescue).
    Hazards:    ValueError if the rescue network never gets link 2 back.
    """
    count = int(params["tunable"]["rl"]["exam_arms"])
    state, kg = Snaps(params, np.random.default_rng(seed)).snaps(count)
    arms = fly_rescue(net, params, state, kg)
    back = arms.slid >= params["fixed"]["arm"]["link2_length_m"]
    # CONTRACT
    if not back.any():
        raise ValueError("the rescue network never gets link 2 back: train it longer first")
    return {"state": arms.state[:, back], "lowest": arms.lowest[back], "last": arms.last[0, back]}


def save_net(name: str, net: list, file=NET_FILE):
    """
    Purpose:    Writes one network into the file and leaves the others as they are.
    Input:      name of the lesson. net. file to write.
    Output:     None.
    Complexity: O(network size).
    Hazards:    Overwrites the older network of the same name.
    """
    nets = (load_nets(file) if Path(file).exists() else {}) | {name: net}
    numbers = {}
    for kept, layers in nets.items():
        for i, (weights, offsets) in enumerate(layers):
            numbers |= {f"{kept}_w{i}": weights, f"{kept}_b{i}": offsets}
    np.savez(file, **numbers)


def train(params: dict, lessons=NETS, file=NET_FILE, seed: int | None = None, report=print):
    """
    Purpose:    The whole training. The best network so far is saved after every stage.
    Input:      params dict. lessons, which ones. file to write. seed, default from params.
                report, where to print.
    Output:     None.
    Complexity: O(steps of all lessons).
    Hazards:    Calm needs a trained rescue network in the same file.
    """
    seed = params["fixed"]["seeds"]["rl"] if seed is None else seed
    torch.set_num_threads(int(params["tunable"]["rl"]["threads"]))
    for name in lessons:
        if name == "draw":
            practice = Draw(params, seed)
        elif name == "rescue":
            practice = Rescue(params, seed)
        else:
            ends = find_ends(load_nets(file)["rescue"], params, seed)
            practice = Calm(params, seed, ends)

        def keep(net, name=name):
            save_net(name, net, file)

        learn(name, practice, params, seed, report, keep)
        report(f"{name}: saved in {file}")


def main():
    """
    Purpose:    Starts training from the command line.
    Input:      None; reads the command line.
    Output:     None.
    Complexity: See train.
    Hazards:    Takes long, and starts from zero every time. Finished stages stay saved.
    """
    parser = argparse.ArgumentParser(description="Train the RL controller")
    parser.add_argument("--lesson", nargs="+", choices=NETS, default=NETS)
    parser.add_argument("--seed", type=int, help="another seed is another try")
    parser.add_argument("--file", type=Path, default=NET_FILE, help="where to save")
    choice = parser.parse_args()

    def report(line):
        print(line, flush=True)

    train(load_params(), choice.lesson, choice.file, choice.seed, report)


if __name__ == "__main__":
    main()
