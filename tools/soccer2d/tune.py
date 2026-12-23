#!/usr/bin/env python3
#
# MIT License
#
# Copyright (c) 2026 NUbots
#
# This file is part of the NUbots codebase.
# See https://github.com/NUbots/NUbots for further info.
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
#
"""Tunes PlayBall's settings in the 2D simulator. Every setting keeps its name and meaning in PlayBall.yaml.

Cross-entropy search: each round tries settings drawn around the current best, all on the same games, and moves towards
the ones that did best. They are scored against two opponents, a scripted one that plays like HTWK and ourselves with
other settings, by goal difference less a cost for every time the ball is given away and every contact. The result is then compared with
where it started on games it has not seen.

  tune.py [--binary soccer2d] [--rounds 8] [--population 14] [--games 24] [--jobs 8] [--opponent PlayBall.yaml]
"""

import argparse
import json
import os
import random
import statistics
import subprocess
from concurrent.futures import ThreadPoolExecutor

import settings

# Settings that may change, and how far
RANGES = {
    "shot_take": (0.3, 0.9),
    "shot_min": (0.05, 0.5),
    "shoot_distance": (2.0, 6.0),
    "pass_discount": (0.6, 1.1),
    "dribble_discount": (0.6, 1.1),
    "loss_weight": (0.2, 1.5),
    "pass_free_bonus": (0.0, 0.3),
    "pass_min_probability": (0.4, 0.85),
    "pass_possession": (0.2, 1.5),
    "min_possession": (0.4, 1.5),
    "pressure_distance": (0.5, 1.5),
    "dribble_speed": (0.6, 1.1),
    "dribble_fast_speed": (0.8, 1.4),
    "dribble_stickiness": (0.02, 0.15),
    "first_time_gain": (0.0, 0.2),
    "clear_distance": (2.0, 8.0),
    "clear_pressure": (0.8, 2.0),
    "model.progress_weight": (0.15, 0.6),
    "model.dribble_clearance": (0.3, 0.9),
    "spots.ahead": (1.0, 4.0),
    "spots.wide": (1.0, 3.0),
}
# The scripted opponent, set so that goals, contacts and falls come out about as in NUSim matches against HTWK
HTWK_LIKE = {"chaser": 1.0, "chaser_prep": 2.0, "chaser_sd": 0.6, "chaser_walk": 0.7, "chaser_kick": 2.0}
START = {"spots.ahead": 2.5, "spots.wide": 2.2}  # Support.yaml's


def arguments(side, values):
    return [f"{side}.{name}={value:g}" for name, value in values.items()]


def play(binary, home, away, games, seed):
    out = subprocess.run(
        [binary, f"games={games}", f"seed={seed}", *arguments("home", home), *arguments("away", away)],
        capture_output=True,
        text=True,
        check=True,
        env={**os.environ, "SOCCER2D_THREADS": "1"},
    )
    return json.loads(out.stdout)


def score(result, turnover_cost, contact_cost=0.02):
    contacts = result["contacts"][0] + result["team_contacts"][0]
    return result["goal_diff"] - turnover_cost * result["turnovers"][0] - contact_cost * contacts


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    here = os.path.dirname(os.path.abspath(__file__))
    parser.add_argument("--binary", default=os.path.join(here, "soccer2d"))
    parser.add_argument("--rounds", type=int, default=8)
    parser.add_argument("--population", type=int, default=14)
    parser.add_argument("--games", type=int, default=24)
    parser.add_argument("--jobs", type=int, default=8)
    parser.add_argument("--turnover-cost", type=float, default=0.01, help="goals each time the ball is given away")
    parser.add_argument("--opponent", help="a PlayBall.yaml for the other NUbots team (default: the current one)")
    parser.add_argument("--only", help="comma separated settings to tune")
    parser.add_argument("--seed", type=int, default=1)
    args = parser.parse_args()

    current = settings.play_ball_settings()
    # (an older file may lack newer settings: then the current ones)
    ourselves = {**current, **settings.play_ball_settings(args.opponent)} if args.opponent else current
    opponents = {"htwk-like": HTWK_LIKE, "nubots": ourselves}
    names = args.only.split(",") if args.only else list(RANGES)
    mean = {n: current.get(n, START.get(n)) for n in names}
    start = dict(mean)
    spread = {n: (RANGES[n][1] - RANGES[n][0]) / 5.0 for n in names}
    rng = random.Random(args.seed)
    pool = ThreadPoolExecutor(args.jobs)

    def evaluate(candidates, games, seed):
        """Mean score of each candidate over the opponents, split into small jobs that share the cores"""
        part = max(1, games // 4)
        jobs = {
            (i, name, k): pool.submit(play, args.binary, {**current, **c}, away, part, seed + 1000 * k)
            for i, c in enumerate(candidates)
            for name, away in opponents.items()
            for k in range(max(1, games // part))
        }
        results = {key: job.result() for key, job in jobs.items()}
        return [
            {name: [r for (j, n, _), r in results.items() if j == i and n == name] for name in opponents}
            for i in range(len(candidates))
        ]

    def total(by_opponent):
        return statistics.mean(statistics.mean(score(r, args.turnover_cost) for r in rs) for rs in by_opponent.values())

    for round_number in range(args.rounds):
        population = [dict(mean)] + [
            {n: min(max(rng.gauss(mean[n], spread[n]), RANGES[n][0]), RANGES[n][1]) for n in names}
            for _ in range(args.population - 1)
        ]
        scores = [total(e) for e in evaluate(population, args.games, 100 * (round_number + 1))]
        ranked = sorted(range(len(population)), key=lambda i: -scores[i])
        elite = [population[i] for i in ranked[: max(3, args.population // 4)]]
        for n in names:
            values = [e[n] for e in elite]
            mean[n] = 0.4 * mean[n] + 0.6 * statistics.mean(values)
            floor = (RANGES[n][1] - RANGES[n][0]) / 25.0
            spread[n] = max(floor, 0.5 * spread[n] + 0.5 * statistics.pstdev(values))
        print(
            f"round {round_number + 1}: mean {scores[0]:+.2f}, best {scores[ranked[0]]:+.2f}, "
            f"average {statistics.mean(scores):+.2f}",
            flush=True,
        )

    # On new games, before and after
    for label, result in zip(("start", "tuned"), evaluate([start, mean], 5 * args.games, 500000)):
        for name, rs in result.items():
            diffs = [r["goal_diff"] for r in rs]
            print(
                f"{label} against {name}: goals {statistics.mean(r['goals'][0] for r in rs):.2f}-"
                f"{statistics.mean(r['goals'][1] for r in rs):.2f}, difference {statistics.mean(diffs):+.2f} +- "
                f"{statistics.stdev(diffs) / len(diffs) ** 0.5:.2f}, given away "
                f"{statistics.mean(r['turnovers'][0] for r in rs):.0f}, passes "
                f"{statistics.mean(r['passes'][0] for r in rs):.0f}, score {total(result):+.2f}"
            )
    for n in names:
        print(f"{n}: {start[n]:.3g} -> {mean[n]:.3g}")


if __name__ == "__main__":
    main()
