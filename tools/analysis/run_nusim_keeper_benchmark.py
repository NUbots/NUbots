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

"""Run two goalkeeper ONNX policies against the same sequence of NUSim shots."""

import argparse
import csv
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import time
from collections import Counter
from datetime import datetime
from pathlib import Path
from uuid import uuid4

import yaml

REPO = Path(__file__).resolve().parents[2]
MODELS = REPO / "module/skill/Keep/data"
BUILD = "/home/booster/build"
SIM = "/workspace/NUSim/mujoco"


def docker(*args, check=True):
    result = subprocess.run(
        ["docker", *map(str, args)],
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    if check and result.returncode:
        raise RuntimeError(result.stdout.strip())
    return result.stdout


def mount(source, target, writable=False):
    return ["-v", f"{source}:{target}:{'rw' if writable else 'ro'}"]


def update_yaml(source, dest, **changes):
    values = yaml.safe_load(source.read_text())
    values.update(changes)
    dest.write_text(yaml.safe_dump(values, sort_keys=False))


def gait_metrics(out, shots):
    on_target = {r["shot"] for r in shots if r["on_target"] == "1"}
    lateral = depth = seconds = 0.0
    previous = None
    with (out / "perception.csv").open() as file:
        for row in csv.DictReader(file):
            if row["phase"] != "2" or row["shot"] not in on_target or not row["true_robot_y"]:
                previous = None
                continue
            sample = (
                row["shot"],
                float(row["t"]),
                float(row["true_robot_x"]),
                float(row["true_robot_y"]),
            )
            if previous and previous[0] == sample[0] and 0 < sample[1] - previous[1] <= 0.2:
                seconds += sample[1] - previous[1]
                depth += abs(sample[2] - previous[2])
                lateral += abs(sample[3] - previous[3])
            previous = sample
    with (out / "feet.csv").open() as file:
        telemetry = [r for r in csv.DictReader(file) if r["base_z"] and r["base_pitch"]]
    if not telemetry:
        raise ValueError("No complete simulator gait samples")
    pitches = sorted(abs(math.degrees(float(r["base_pitch"]))) for r in telemetry)
    heights = sorted(float(r["base_z"]) for r in telemetry)
    return dict(
        base_height_p01_m=heights[math.ceil(0.01 * len(heights)) - 1],
        abs_trunk_pitch_p95_deg=pitches[math.ceil(0.95 * len(pitches)) - 1],
        on_target_lateral_m_s=lateral / seconds if seconds else None,
        on_target_depth_m_s=depth / seconds if seconds else None,
    )


def run_case(args, role, model, out):
    out.mkdir()
    config = out / "config"
    shutil.copytree(args.runtime / "config", config)
    role_config = config / "bin/nusim" / role
    role_config.mkdir(parents=True, exist_ok=True)
    model_path = f"/policy/{model.name}"
    walk_baseline = role == "keeperwalk"
    policy = "walk" if walk_baseline else "goalkeeper"
    policy_config = "Walk.yaml" if walk_baseline else "Keep.yaml"
    if args.walk_speed is not None:
        update_yaml(config / "WalkKeeper.yaml", role_config / "WalkKeeper.yaml", max_speed=args.walk_speed)
    (role_config / policy_config).write_text(yaml.safe_dump({"model_path": model_path}))
    update_yaml(
        config / "KeeperShotBenchmark.yaml",
        role_config / "KeeperShotBenchmark.yaml",
        num_shots=args.shots,
        seed=args.seed,
        csv_path="/out/shots.csv",
        perception_csv_path="/out/perception.csv",
    )
    if role in ("keeperball", "keeperwalk"):
        update_yaml(role_config / "Yolo.yaml", role_config / "Yolo.yaml", device="cpu")
    sim_config = args.sim / "mujoco/config/simulation.yaml"
    update_yaml(sim_config, out / "simulation.yaml", foot_log="/out/feet.csv")
    net = "keeper-" + uuid4().hex[:12]
    sim, keeper = net + "-sim", net + "-controller"
    user = ["--user", f"{os.getuid()}:{os.getgid()}"]
    output = mount(out, "/out", writable=True)
    print(f"{model.name}, {role}, seed {args.seed} -> {out}", flush=True)
    docker("network", "create", "--internal", net)
    try:
        docker(
            "run",
            "-d",
            "--name",
            sim,
            "--hostname",
            "nusim",
            "--network",
            net,
            "--ipc",
            "shareable",
            "--shm-size",
            "256m",
            *user,
            "-e",
            "EGL_PLATFORM=surfaceless",
            "-e",
            "LP_NUM_THREADS=2",
            *mount(args.sim, "/workspace/NUSim"),
            *output,
            *mount(out / "simulation.yaml", SIM + "/config/simulation.yaml"),
            "-w",
            SIM,
            "k1sim:latest",
            "./build-docker/bin/sim/soccer",
            "--headless",
            "--field",
            "middle",
            "--keyframe",
            "goalie",
            "--record",
            "/out/replay.rcs",
        )
        docker(
            "run",
            "-d",
            "--name",
            keeper,
            "--network",
            "container:" + sim,
            "--ipc",
            "container:" + sim,
            *user,
            "-e",
            "OMP_NUM_THREADS=2",
            "-e",
            "FASTRTPS_DEFAULT_PROFILES_FILE=/opt/fastdds.xml",
            *mount(args.runtime, BUILD),
            *mount(config, BUILD + "/config"),
            *output,
            *mount(model, model_path),
            *mount(REPO / "tools/fastdds_default_profiles.xml", "/opt/fastdds.xml"),
            "-w",
            BUILD,
            "--entrypoint",
            "/usr/bin/stdbuf",
            args.controller_image,
            "-oL",
            "-eL",
            "bin/nusim/" + role,
        )

        deadline = time.monotonic() + max(60, args.shots * 15 + 60)
        progress_time = time.monotonic()
        completed = 0
        last_count = 0
        while time.monotonic() < deadline:
            log = docker("logs", keeper)
            if "BENCHMARK DONE:" in log:
                break
            if f"Failed to load {policy} policy" in log:
                raise RuntimeError(f"Could not load the {policy} policy")
            for name in (sim, keeper):
                if docker("inspect", "-f", "{{.State.Running}}", name).strip() != "true":
                    raise RuntimeError(f"{name} exited early")
            shots = out / "shots.csv"
            if shots.exists():
                with shots.open() as file:
                    count = sum(1 for _ in csv.DictReader(file))
                if count > completed:
                    completed, progress_time = count, time.monotonic()
                if count >= last_count + 10:
                    last_count = count
                    print(f"  {count}/{args.shots} shots", flush=True)
            if time.monotonic() - progress_time > 75:
                raise TimeoutError(f"No further shots after {completed}. See telemetry and logs in {out}")
            time.sleep(2)
        else:
            raise TimeoutError(f"No completed benchmark before timeout. See logs in {out}")
        if not any(f"Loaded {policy} policy" in line and model_path in line for line in log.splitlines()):
            raise RuntimeError("The role did not confirm loading the selected policy")
    finally:
        for name, label in ((keeper, "keeper"), (sim, "sim")):
            docker("stop", "-t", "5", name, check=False)
            (out / (label + ".log")).write_text(docker("logs", name, check=False))
            docker("rm", name, check=False)
        docker("network", "rm", net, check=False)
    with (out / "shots.csv").open() as file:
        rows = list(csv.DictReader(file))
    if len(rows) != args.shots or [int(row["shot"]) for row in rows] != list(range(1, args.shots + 1)):
        raise ValueError("Incomplete shot CSV")
    for artifact in ("perception.csv", "feet.csv", "replay.rcs"):
        if (out / artifact).stat().st_size < 256:
            raise ValueError(f"Missing or empty telemetry in {artifact}")
    if role in ("keeperball", "keeperwalk"):
        with (out / "perception.csv").open() as file:
            if not any(int(r["raw_count"] or 0) > 0 for r in csv.DictReader(file)):
                raise ValueError("Camera benchmark recorded zero ball detections")
    counts = Counter(row["outcome"] for row in rows)
    contested = counts["saved"] + counts["conceded"]
    total_falls = int(re.search(r"falls during shots, (\d+) in all", log).group(1))
    result = dict(
        role=role,
        model=model.name,
        sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
        seed=args.seed,
        shots=len(rows),
        on_target=sum(int(r["on_target"]) for r in rows),
        outcomes=dict(counts),
        contested=contested,
        save_rate=counts["saved"] / contested if contested else None,
        falls=total_falls,
        shots_with_fall=sum(int(r["fell"]) for r in rows),
        gait=gait_metrics(out, rows),
    )
    if walk_baseline:
        settings = yaml.safe_load((config / "WalkKeeper.yaml").read_text())
        override = role_config / "WalkKeeper.yaml"
        if override.exists():
            settings.update(yaml.safe_load(override.read_text()) or {})
        result["walk_keeper"] = settings
    (out / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result), flush=True)
    launches = [(r["start_x"], r["start_y"], r["target_y"], r["speed"]) for r in rows]
    return launches, result


def write_comparison(out, results):
    rows = []
    for result in results:
        row = {
            k: result[k]
            for k in (
                "model",
                "role",
                "seed",
                "shots",
                "on_target",
                "contested",
                "save_rate",
                "falls",
            )
        }
        row.update({k: result["outcomes"].get(k, 0) for k in ("saved", "conceded", "stopped", "post", "wide")})
        row.update(result["gait"])
        rows.append(row)
    with (out / "comparison.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime", type=Path, required=True)
    parser.add_argument("--sim", type=Path, default=REPO.parent / "NUSim")
    parser.add_argument("--controller-image", required=True, help="NUbots Docker image matching the runtime")
    parser.add_argument("--shots", type=int, default=40)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--role", choices=("keepershots", "keeperball", "keeperwalk"), default="keeperball")
    parser.add_argument(
        "--model",
        action="append",
        type=Path,
        help="ONNX file; repeat to compare policies",
    )
    parser.add_argument("--output", type=Path, help="New directory for this comparison")
    parser.add_argument("--walk-speed", type=float, help="Lateral speed cap (m/s) for keeperwalk")
    args = parser.parse_args()
    if args.walk_speed is not None and (
        args.role != "keeperwalk" or not math.isfinite(args.walk_speed) or args.walk_speed < 0
    ):
        parser.error("--walk-speed requires keeperwalk and a finite, nonnegative speed")
    if args.role == "keeperwalk" and not args.model:
        args.model = [REPO / "module/skill/Walk/data/k1_walk_mjlab.onnx"]
    models = [
        m.resolve(strict=True)
        for m in (
            args.model
            or [
                MODELS / "k1_save_only_gait_m100.onnx",
                MODELS / "k1_goalkeeper_v3m1400.onnx",
            ]
        )
    ]
    if args.shots < 1 or not 0 <= args.seed < 2**32:
        parser.error("shots must be positive and seed must be an unsigned 32-bit integer")
    if len({m.stem for m in models}) != len(models):
        parser.error("model filenames must be distinct")
    args.runtime = args.runtime.resolve(strict=True)
    args.sim = args.sim.resolve(strict=True)
    out = (
        args.output or Path.cwd() / "recordings" / "keeper-benchmarks" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    ).resolve()
    out.mkdir(parents=True, exist_ok=False)
    reference = None
    results = []
    for model in models:
        launches, result = run_case(args, args.role, model, out / model.stem)
        if reference is not None and launches != reference:
            raise ValueError("The policies received different shot schedules")
        reference = launches
        results.append(result)
    write_comparison(out, results)


if __name__ == "__main__":
    main()
