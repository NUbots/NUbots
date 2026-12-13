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

from concurrent.futures import ThreadPoolExecutor

from utility.dockerise import run_on_docker

from . import common


@run_on_docker
def register(command):
    command.description = (
        "Replay recordings through FieldLocalisationSRIF (roles/srif/replay.role) and score the field pose against"
        " NUSim ground truth or calibrated mocap (`./b srif calibrate`)"
    )
    command.add_argument("recordings", nargs="+", help="NBS recordings with RobotPoseGroundTruth or MotionCapture")
    command.add_argument("--config", default=None, help="FieldLocalisationSRIF yaml override to replay with")
    command.add_argument("--live", action="store_true", help="Score the Field recorded on the robot instead")
    command.add_argument(
        "--split",
        type=float,
        default=None,
        help="Also score before and after this fraction of each recording, e.g. 0.65 for a tune/held-out split",
    )


def table(name, r):
    if r is None:
        return f"  {name:10s} no output"
    return (
        f"  {name:10s} pos rmse {r['pos_rmse']:.3f}  median {r['pos_median']:.3f}  p95 {r['pos_p95']:.3f}"
        f"  max {r['pos_max']:.3f} m | yaw rmse {r['yaw_rmse']:.2f}  p95 {r['yaw_p95']:.2f} deg"
        f" | NEES {r['nees']:.1f}  in 95% {r['in95'] * 100:.0f}% | stale {r['stale'] * 100:.1f}%"
    )


@run_on_docker
def run(recordings, config, live, split, **kwargs):
    srif_yaml = open(config).read() if config else ""

    def one(rec):
        d = common.prepare(rec)
        if live:
            if "field" not in d:
                return rec, None, "no recorded Field"
            field = d["field"]
        else:
            field = common.replay(rec, srif_yaml, common.field_yaml_for(d))
        parts = [("all", None, None)]
        if split is not None:
            parts += [("before", None, split), ("after", split, None)]
        return rec, [(n, common.score(d, field, a, b)) for n, a, b in parts], None

    with ThreadPoolExecutor(len(recordings)) as ex:
        for rec, parts, err in ex.map(one, recordings):
            print(rec)
            if err:
                print(f"  {err}")
                continue
            for name, r in parts:
                print(table(name, r))
