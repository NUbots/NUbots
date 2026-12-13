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

import json
import os
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import yaml

import b
from utility.dockerise import run_on_docker

from . import common

SRIF_CONFIG = os.path.join(
    b.project_dir, "module", "localisation", "FieldLocalisationSRIF", "data", "config", "FieldLocalisationSRIF.yaml"
)

# name, low, high, log scale
SPACE = [
    ("process.sigma_yaw", 1e-3, 0.2, True),
    ("process.sigma_pos_xy", 0.02, 1.0, True),
    ("process.sigma_vel", 0.1, 3.0, True),
    ("process.sigma_omega", 0.01, 1.0, True),
    ("odometry_velocity_sigma", 0.05, 1.5, True),
    ("measurement.inlier_probability", 0.1, 0.95, False),
    ("measurement.min_confidence", 0.02, 0.7, False),
    ("measurement.sigma_angular", 0.02, 0.12, True),
    ("measurement.gate_angle", 0.3, 1.6, False),
    ("measurement.gate_yaw_scale", 1.0, 5.0, False),
]


@run_on_docker
def register(command):
    command.description = (
        "Tune FieldLocalisationSRIF's noise parameters with Optuna by replaying recordings through roles/srif/replay."
        " The search scores the first part of each mocap recording plus the NUSim guard recordings; the rest of each"
        " mocap recording and the NUSim holdouts are only reported."
    )
    command.add_argument("--mocap", nargs="+", default=[], help="Calibrated mocap recordings (`./b srif calibrate`)")
    command.add_argument("--nusim", nargs="*", default=[], help="NUSim recordings scored by the search")
    command.add_argument("--nusim-holdout", nargs="*", default=[], help="NUSim recordings only reported")
    command.add_argument("--split", type=float, default=0.65, help="Fraction of each mocap recording to tune on")
    command.add_argument("--nusim-weight", type=float, default=0.5, help="Weight of the NUSim guard in the objective")
    command.add_argument("--trials", type=int, default=300)
    command.add_argument("--jobs", type=int, default=2, help="Trials run at once; each replays all its recordings")
    command.add_argument("--seed", type=int, default=1)
    command.add_argument("--top", type=int, default=5, help="Trials to re-score on the holdouts at the end")
    command.add_argument("--perturb", type=int, default=16, help="Random +-15%% nudges of the best trial to check")
    command.add_argument("--output", default="srif_tune", help="Directory for results.json and best.yaml")


def current_values():
    with open(SRIF_CONFIG) as f:
        cfg = yaml.safe_load(f)
    out = {}
    for name, *_ in SPACE:
        node = cfg
        for k in name.split("."):
            node = node[k]
        out[name] = float(node)
    return out


@run_on_docker
def run(mocap, nusim, nusim_holdout, split, nusim_weight, trials, jobs, seed, top, perturb, output, **kwargs):
    import optuna

    if not mocap and not nusim:
        raise SystemExit("Give at least one --mocap or --nusim recording")
    recordings = mocap + nusim + nusim_holdout
    data = {rec: common.prepare(rec) for rec in recordings}
    field_yaml = {rec: common.field_yaml_for(data[rec]) for rec in recordings}

    def evaluate(params, recs):
        srif_yaml = common.overrides_yaml(params)

        def one(rec):
            field = common.replay(rec, srif_yaml, field_yaml[rec])
            d = data[rec]
            if rec in mocap:
                return rec, dict(
                    tune=common.score(d, field, None, split),
                    hold=common.score(d, field, split, None),
                    all=common.score(d, field),
                )
            return rec, dict(all=common.score(d, field))

        with ThreadPoolExecutor(len(recs)) as ex:
            return dict(ex.map(one, recs))

    def objective_parts(res, base):
        lab = [common.cost(res[r]["tune"]) / common.cost(base[r]["tune"]) for r in mocap]
        sim = [common.cost(res[r]["all"]) / common.cost(base[r]["all"]) for r in nusim]
        return (np.mean(lab) if lab else 0.0), (np.mean(sim) if sim else 0.0)

    def objective_value(lab, sim):
        return (lab + nusim_weight * sim) if mocap and nusim else lab + sim

    current = current_values()
    print("Scoring the current config")
    base = evaluate(current, recordings)

    def summary(res):
        lines = []
        for rec in recordings:
            for part, r in res[rec].items():
                if r is None:
                    lines.append(f"    {os.path.basename(rec)} {part}: no output")
                    continue
                lines.append(
                    f"    {os.path.basename(rec):28s} {part:4s} pos rmse {r['pos_rmse']:.3f} median {r['pos_median']:.3f}"
                    f" p95 {r['pos_p95']:.3f} m  yaw rmse {r['yaw_rmse']:.2f} deg  NEES {r['nees']:.1f}"
                    f" in95 {r['in95'] * 100:.0f}%"
                )
        return "\n".join(lines)

    print(summary(base))

    def objective(trial):
        params = {n: trial.suggest_float(n, lo, hi, log=lg) for n, lo, hi, lg in SPACE}
        res = evaluate(params, mocap + nusim)
        lab, sim = objective_parts(res, base)
        trial.set_user_attr("lab", lab)
        trial.set_user_attr("sim", sim)
        return objective_value(lab, sim)

    optuna.logging.set_verbosity(optuna.logging.WARNING)
    study = optuna.create_study(
        sampler=optuna.samplers.TPESampler(seed=seed, multivariate=True, n_startup_trials=min(40, trials // 4))
    )
    study.enqueue_trial(current)

    def progress(st, t):
        print(
            f"trial {t.number:4d}  {t.value:.4f}  (mocap {t.user_attrs['lab']:.3f}, nusim {t.user_attrs['sim']:.3f})"
            f"  best {st.best_value:.4f} at {st.best_trial.number}",
            flush=True,
        )

    study.optimize(objective, n_trials=trials, n_jobs=jobs, callbacks=[progress])

    done = sorted([t for t in study.trials if t.value is not None], key=lambda t: t.value)
    results = dict(current=dict(params=current, scores=base), top=[], spread={}, perturbed=[])
    print(f"\nThe current config scores {objective_value(1.0, 1.0):.4f} by construction")
    for t in done[:top]:
        res = evaluate(t.params, recordings)
        print(f"Trial {t.number}: objective {t.value:.4f}")
        print(summary(res))
        results["top"].append(dict(number=t.number, value=t.value, params=t.params, scores=res))

    print("\nparameter                          current     best   top-15 min / median / max   search range")
    top15 = done[:15]
    for n, lo, hi, _ in SPACE:
        v = np.array([t.params[n] for t in top15])
        edge = " <- at an edge" if np.median(v) < lo * 1.15 or np.median(v) > hi * 0.9 else ""
        print(
            f"{n:34s} {current[n]:8.4g} {done[0].params[n]:8.4g}   {v.min():.4g} / {np.median(v):.4g} / {v.max():.4g}"
            f"   [{lo}, {hi}]{edge}"
        )
        results["spread"][n] = [float(v.min()), float(np.median(v)), float(v.max())]

    if perturb:
        print(f"\nNudging every parameter of trial {done[0].number} by up to +-15%, {perturb} times")
        rng = np.random.default_rng(seed)
        values = []
        for _ in range(perturb):
            params = {k: v * rng.uniform(0.85, 1.15) for k, v in done[0].params.items()}
            res = evaluate(params, recordings)
            values.append(objective_value(*objective_parts(res, base)))
            results["perturbed"].append(dict(params=params, scores=res))
        print(f"objective {min(values):.4f} to {max(values):.4f} (best trial {done[0].value:.4f})")

    os.makedirs(output, exist_ok=True)
    with open(os.path.join(output, "results.json"), "w") as f:
        json.dump(results, f, indent=1)
    with open(os.path.join(output, "best.yaml"), "w") as f:
        f.write(f"# ./b srif tune trial {done[0].number}, objective {done[0].value:.4f}\n")
        f.write(common.overrides_yaml(done[0].params))
    print(f"\nWrote {output}/results.json and {output}/best.yaml (score it with `./b srif score --config`)")
