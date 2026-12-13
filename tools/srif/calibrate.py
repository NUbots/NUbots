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

import numpy as np

from utility.dockerise import run_on_docker

from . import common


@run_on_docker
def register(command):
    command.description = (
        "Fit a mocap recording's ground truth for `./b srif score` and `./b srif tune`: the mocap to field transform,"
        " the rigid body's heading offset and its lever arm on the torso. Fitted only to YOLO landmarks and odometry,"
        " never to localisation's output. Writes <recording>.srif_ground_truth.json."
    )
    command.add_argument("recording", help="NBS recording with MotionCapture, Sensors and BoundingBoxes")
    command.add_argument("--rigid-body", default=None, help="Motive rigid body name (default: the only one)")
    command.add_argument("--field", default="lab", help="FieldDescription preset the recording was made on")
    command.add_argument(
        "--start-facing",
        choices=["-x", "+x"],
        default="-x",
        help="Which way the robot faced at the start; resolves the field's mirror symmetry (kick-off faces -x)",
    )
    command.add_argument("--min-confidence", type=float, default=0.6, help="Ignore weaker YOLO detections")
    command.add_argument("--max-range", type=float, default=4.0, help="Ignore detections further than this [m]")


def residuals(p, d, dets, m, lms):
    """Distance from each detection, placed with the ground-truth pose, to the nearest landmark of its type."""
    ft = common.torso_in_field(p, m)
    wt = common.interp_odo(d, dets[:, 0])
    a = ft[:, 2] - wt[:, 2]
    dx, dy = dets[:, 3] - wt[:, 0], dets[:, 4] - wt[:, 1]
    f = np.stack([np.cos(a) * dx - np.sin(a) * dy + ft[:, 0], np.sin(a) * dx + np.cos(a) * dy + ft[:, 1]], -1)
    rng = np.hypot(dets[:, 3] - dets[:, 5], dets[:, 4] - dets[:, 6])
    r = np.empty(len(dets))
    for k, lm in enumerate(lms):
        sel = dets[:, 1] == k
        if np.any(sel):
            r[sel] = np.min(np.linalg.norm(f[sel, None, :] - lm[None], axis=-1), axis=1)
    # Ground-projection error grows with range
    return r / (0.05 + 0.1 * rng)


@run_on_docker
def run(recording, rigid_body, field, start_facing, min_confidence, max_range, **kwargs):
    from scipy.optimize import least_squares

    d = common.load(recording)
    if "mocap" not in d:
        raise SystemExit(f"{recording} has no MotionCapture")
    bodies = sorted(set(d["mocap_body"]))
    if rigid_body is None:
        if len(bodies) != 1:
            raise SystemExit(f"Choose a rigid body with --rigid-body: {bodies}")
        rigid_body = bodies[0]
    d["mocap_t"], d["mocap_xy"], d["mocap_yaw"], clock = common.mocap_clock(d["mocap"][d["mocap_body"] == rigid_body])
    print(
        f"Mocap clock: {clock['frames']} frames, drift {clock['drift_ppm']:.1f} ppm, fit residual"
        f" {clock['residual_ms']:.2f} ms, latest packet {clock['max_late_s']:.2f} s late"
    )

    dets = d["dets"]
    rng = np.hypot(dets[:, 3] - dets[:, 5], dets[:, 4] - dets[:, 6])
    dets = dets[(dets[:, 2] > min_confidence) & (rng < max_range)]
    m = common.mocap_at(d, dets[:, 0])
    ok = ~np.isnan(m[:, 0])
    dets, m = dets[ok], m[ok]
    lms = common.landmarks(field)
    print(f"Fitting to {len(dets)} landmark detections")

    # Multi-start over the mocap frame's quarter turn and the rigid body's heading offset
    fits = []
    for th0 in (0, 90, 180, -90):
        for psi0 in range(-180, 180, 45):
            p0 = np.radians([th0, 0, 0, psi0, 0, 0]) * [1, 0, 0, 1, 0, 0]
            sol = least_squares(residuals, p0, args=(d, dets, m, lms), loss="cauchy", f_scale=1.0)
            fits.append(sol)
    best = min(f.cost for f in fits)
    # The field is symmetric: keep the near-optimal fits and pick the one facing the given way at the start
    candidates = [f for f in fits if f.cost < best * 1.01]
    start = common.mocap_at(d, d["mocap_t"][:1])
    want = 0.0 if start_facing == "+x" else np.pi
    sol = min(candidates, key=lambda f: abs(common.wrap(common.torso_in_field(f.x, start)[0, 2] - want)))
    p = sol.x.copy()
    p[0], p[3] = common.wrap(p[0]), common.wrap(p[3])
    r = residuals(p, d, dets, m, lms)
    start_pose = common.torso_in_field(p, start)[0]

    print(f"mocap -> field rotation   {np.degrees(p[0]):8.2f} deg")
    print(f"mocap -> field offset     ({p[1]:.3f}, {p[2]:.3f}) m")
    print(f"rigid body heading offset {np.degrees(p[3]):8.2f} deg")
    print(f"rigid body lever arm      ({p[4]:.3f}, {p[5]:.3f}) m in the torso frame")
    print(f"start pose                ({start_pose[0]:.2f}, {start_pose[1]:.2f}) m, {np.degrees(start_pose[2]):.1f} deg")
    print(f"median normalised residual {np.median(r):.3f}; {len(candidates)} near-equal fits (mirror pairs)")

    out = dict(
        rigid_body=rigid_body,
        field_type=field,
        params=[float(v) for v in p],
        params_doc="theta, tx, ty, psi, lx, ly: field = R(theta) mocap + t; torso yaw = rigid body yaw + theta - psi;"
        " rigid body = torso + R(torso yaw) l",
        clock=clock,
        detections=len(dets),
        median_residual=float(np.median(r)),
    )
    with open(common.ground_truth_path(recording), "w") as f:
        json.dump(out, f, indent=2)
    print(f"Wrote {common.ground_truth_path(recording)}")
