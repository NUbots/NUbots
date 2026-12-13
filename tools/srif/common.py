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

"""Shared pieces of `./b srif`: recording loading, mocap ground truth, scoring and replaying SRIF offline."""

import json
import os
import re
import subprocess
import threading

import numpy as np
import yaml

import b
from utility.nbs import LinearDecoder

BUILD_DIR = os.path.join(b.project_dir, "..", "build")
REPLAY_BINARY = os.path.join("bin", "srif", "replay")
FIELD_DESCRIPTION = os.path.join(
    b.project_dir, "module", "support", "configuration", "SoccerConfig", "data", "config", "FieldDescription.yaml"
)
NUSIM_FIELD_DESCRIPTION = os.path.join(os.path.dirname(FIELD_DESCRIPTION), "nusim", "FieldDescription.yaml")
NBS_PLAYBACK = os.path.join(
    b.project_dir, "module", "tools", "NBSPlayback", "data", "config", "bin", "srif", "replay", "NBSPlayback.yaml"
)

# YOLO class -> SRIF landmark type (FieldMap::LandmarkType order)
LANDMARK_CLASSES = {"LCross": 0, "TCross": 1, "XCross": 2, "Goalpost": 3}


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def iso3(m):
    """4x4 numpy matrix from an iso3 message (columns x, y, z, t)."""
    return np.array([[c.x, c.y, c.z, c.t] for c in (m.x, m.y, m.z, m.t)]).T


def planar(H):
    """(x, y, yaw) of the frame H maps from, e.g. the torso in world from Htw."""
    Hinv = np.linalg.inv(H)
    return np.array([Hinv[0, 3], Hinv[1, 3], np.arctan2(Hinv[1, 0], Hinv[0, 0])])


def seconds(ts):
    return ts.seconds + ts.nanos * 1e-9


def ground_truth_path(recording):
    return os.path.splitext(recording)[0] + ".srif_ground_truth.json"


# --- Field ------------------------------------------------------------------------------------------------------------


def field_dimensions(field_type):
    with open(FIELD_DESCRIPTION) as f:
        return yaml.safe_load(f)["presets"][field_type]


def landmarks(field_type):
    """Landmark positions per type, matching FieldMap.cpp."""
    d = field_dimensions(field_type)
    hl, hw = d["FieldLength"] / 2, d["FieldWidth"] / 2
    pal, paw = d.get("PenaltyAreaLength", 0), d.get("PenaltyAreaWidth", 0)
    gal, gaw = d["GoalAreaLength"], d["GoalAreaWidth"]
    signs = [(sx, sy) for sx in (-1, 1) for sy in (-1, 1)]
    l_ = [(sx * hl, sy * hw) for sx, sy in signs] + [(sx * (hl - gal), sy * gaw / 2) for sx, sy in signs]
    t_ = [(0, hw), (0, -hw)] + [(sx * hl, sy * gaw / 2) for sx, sy in signs]
    if pal and paw:
        l_ += [(sx * (hl - pal), sy * paw / 2) for sx, sy in signs]
        t_ += [(sx * hl, sy * paw / 2) for sx, sy in signs]
    x_ = [(0, 0), (0, d["CenterCircleDiameter"] / 2), (0, -d["CenterCircleDiameter"] / 2)]
    if d.get("PenaltyMarkDistance", 0):
        x_ += [(hl - d["PenaltyMarkDistance"], 0), (-hl + d["PenaltyMarkDistance"], 0)]
    g_ = [(sx * hl, sy * d["GoalWidth"] / 2) for sx, sy in signs]
    return [np.array(p, dtype=float) for p in (l_, t_, x_, g_)]


# --- Recordings -------------------------------------------------------------------------------------------------------


def load(recording, rigid_body=None):
    """Odometry, landmark detections, and mocap or NUSim ground truth from a recording.

    Times are on the robot's NUClear clock: Sensors and BoundingBoxes use their own timestamps, NUSim ground truth its
    log time, and mocap NatNet capture times mapped onto the robot clock.
    """
    types = [
        "message.input.Sensors",
        "message.vision.BoundingBoxes",
        "message.input.MotionCapture",
        "message.localisation.RobotPoseGroundTruth",
        "message.localisation.Field",
    ]
    sens_t, sens_log_t, odo = [], [], []
    dets = []
    mocap, mocap_body = [], []
    gt_t, gt = [], []
    field = []
    for packet in LinearDecoder(recording, types=types, show_progress=False):
        name = packet.type.name
        msg = packet.msg
        log_t = packet.emit_timestamp * 1e-6
        if name == "message.input.Sensors":
            sens_t.append(seconds(msg.timestamp))
            sens_log_t.append(log_t)
            odo.append(planar(iso3(msg.Htw)))
        elif name == "message.vision.BoundingBoxes":
            t = seconds(msg.timestamp)
            Hwc = np.linalg.inv(iso3(msg.Hcw))
            for box in msg.bounding_boxes:
                if box.name not in LANDMARK_CLASSES:
                    continue
                c = np.array([[v.x, v.y, v.z] for v in box.corners]).T
                # Box centre for intersections, bottom-centre for posts, as MeasurementFieldLandmarks does
                ray = c[:, 2] + c[:, 3] if box.name == "Goalpost" else c.sum(axis=1)
                rw = Hwc[:3, :3] @ (ray / np.linalg.norm(ray))
                cw = Hwc[:3, 3]
                if rw[2] > -1e-3:
                    continue
                g = cw - rw * cw[2] / rw[2]
                dets.append([t, LANDMARK_CLASSES[box.name], box.confidence, g[0], g[1], cw[0], cw[1]])
        elif name == "message.input.MotionCapture":
            for rb in msg.rigid_bodies:
                if rigid_body is None or rb.name == rigid_body:
                    q = rb.rotation
                    yaw = np.arctan2(2 * (q.t * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                    mocap.append([log_t, msg.natnet_timestamp, rb.position.x, rb.position.y, yaw, rb.tracking_valid])
                    mocap_body.append(rb.name)
        elif name == "message.localisation.RobotPoseGroundTruth":
            gt_t.append(log_t)
            gt.append(planar(np.linalg.inv(iso3(msg.Hft))))
        elif name == "message.localisation.Field":
            H = iso3(msg.Hfw)
            C = np.array([[v.x, v.y, v.z] for v in (msg.covariance.x, msg.covariance.y, msg.covariance.z)]).T
            field.append((log_t, [H[0, 3], H[1, 3], np.arctan2(H[1, 0], H[0, 0])], C))

    order = np.argsort(sens_t)
    out = dict(sens_t=np.array(sens_t)[order], odo=np.array(odo)[order], dets=np.array(dets).reshape(-1, 7))
    if gt_t:
        # NUSim emits ground truth with Sensors, so put odometry on the log clock too
        out["sens_t"] = np.array(sens_log_t)[order]
        out["gt_t"], out["gt"] = np.array(gt_t), np.array(gt)
    if mocap:
        out["mocap"] = np.array(mocap, dtype=float)
        out["mocap_body"] = np.array(mocap_body)
    if field:
        out["field"] = (np.array([f[0] for f in field]), np.array([f[1] for f in field]), np.array([f[2] for f in field]))
    return out


def interp_odo(d, t):
    """Torso (x, y, yaw) in odometry world at times t."""
    o = d["odo"]
    return np.stack(
        [np.interp(t, d["sens_t"], o[:, 0]), np.interp(t, d["sens_t"], o[:, 1]), np.interp(t, d["sens_t"], np.unwrap(o[:, 2]))],
        axis=-1,
    )


# --- Mocap ground truth -----------------------------------------------------------------------------------------------


def mocap_clock(mocap):
    """Map NatNet timestamps onto the robot clock by fitting the least-delayed packets (lower delay envelope).

    Returns times, positions, yaws and fit statistics, with duplicate and untracked frames removed.
    """
    recv, nat = mocap[:, 0], mocap[:, 1]
    order = np.argsort(nat)
    m = mocap[order]
    _, unique = np.unique(m[:, 1], return_index=True)
    m = m[unique]
    recv, nat = m[:, 0], m[:, 1]
    n0, r0 = nat[0], recv[0]
    slope, offset = 1.0, np.min(recv - nat)
    bins = np.floor(nat - n0).astype(int)
    for i in range(6):
        delay = recv - (offset + slope * nat)
        sel = np.array([np.flatnonzero(bins == k)[np.argmin(delay[bins == k])] for k in np.unique(bins)])
        if i:
            # Drop seconds where every packet was late
            e = recv[sel] - (offset + slope * nat[sel])
            sel = sel[e < np.median(e) + 0.005]
        slope, a = np.polyfit(nat[sel] - n0, recv[sel] - r0, 1)
        offset = a + r0 - slope * n0
    t = offset + slope * nat
    stats = dict(
        drift_ppm=(slope - 1) * 1e6,
        residual_ms=float(np.std(recv[sel] - t[sel]) * 1e3),
        frames=len(t),
        max_late_s=float(np.max(recv - t)),
    )
    valid = m[:, 5] > 0
    return t[valid], m[valid, 2:4], m[valid, 4], stats


def mocap_at(d, t, max_gap=0.05):
    """Rigid body (x, y, yaw) in the mocap frame at times t; NaN across gaps longer than max_gap."""
    mt = d["mocap_t"]
    i = np.clip(np.searchsorted(mt, t), 1, len(mt) - 1)
    ok = (np.maximum(t - mt[i - 1], mt[i] - t) < max_gap) & (t >= mt[0]) & (t <= mt[-1])
    out = np.stack(
        [
            np.interp(t, mt, d["mocap_xy"][:, 0]),
            np.interp(t, mt, d["mocap_xy"][:, 1]),
            np.interp(t, mt, np.unwrap(d["mocap_yaw"])),
        ],
        axis=-1,
    )
    out[~ok] = np.nan
    return out


def torso_in_field(p, m):
    """Torso (x, y, yaw) in field from rigid-body poses m in mocap.

    p = (theta, tx, ty, psi, lx, ly): mocap -> field rotation and translation, the rigid body's heading offset from
    the torso, and the rigid body's position in the torso frame.
    """
    th, tx, ty, psi, lx, ly = p
    c, s = np.cos(th), np.sin(th)
    yaw = m[:, 2] + th - psi
    cy, sy = np.cos(yaw), np.sin(yaw)
    x = c * m[:, 0] - s * m[:, 1] + tx - (cy * lx - sy * ly)
    y = s * m[:, 0] + c * m[:, 1] + ty - (sy * lx + cy * ly)
    return np.stack([x, y, yaw], axis=-1)


def attach_ground_truth(d, recording):
    """Add mocap_* and the calibration from the recording's sidecar file to d."""
    with open(ground_truth_path(recording)) as f:
        cal = json.load(f)
    d["mocap_t"], d["mocap_xy"], d["mocap_yaw"], _ = mocap_clock(d["mocap"][d["mocap_body"] == cal["rigid_body"]])
    d["calibration"] = np.array(cal["params"])
    d["field_type"] = cal["field_type"]
    return d


def ground_truth(d, dt=0.1):
    """Ground-truth torso (x, y, yaw) in field on a regular grid."""
    if "gt_t" in d:
        t = np.arange(d["gt_t"][0], d["gt_t"][-1], dt)
        g = d["gt"]
        return t, np.stack(
            [np.interp(t, d["gt_t"], g[:, 0]), np.interp(t, d["gt_t"], g[:, 1]), np.interp(t, d["gt_t"], np.unwrap(g[:, 2]))],
            axis=-1,
        )
    t = np.arange(d["mocap_t"][0], d["mocap_t"][-1], dt)
    m = mocap_at(d, t)
    ok = ~np.isnan(m[:, 0]) & (t >= d["sens_t"][0]) & (t <= d["sens_t"][-1])
    return t[ok], torso_in_field(d["calibration"], m[ok])


# --- Scoring ----------------------------------------------------------------------------------------------------------


def score(d, field, t_from=None, t_to=None, max_stale=1.0):
    """Errors of the torso pose a consumer would compute (latest Hfw x odometry) against ground truth.

    field = (availability times, Hfw as (x, y, yaw), 3x3 covariances). t_from/t_to are fractions of the recording.
    """
    field_t, Hfw, cov = field
    t, gt = ground_truth(d)
    i = np.searchsorted(field_t, t, side="right") - 1
    valid = i >= 0
    i = np.maximum(i, 0)
    f = Hfw[i]
    w = interp_odo(d, t)
    c, s = np.cos(f[:, 2]), np.sin(f[:, 2])
    est = np.stack([c * w[:, 0] - s * w[:, 1] + f[:, 0], s * w[:, 0] + c * w[:, 1] + f[:, 1], w[:, 2] + f[:, 2]], -1)

    span = t[-1] - t[0]
    lo = t[0] + span * (t_from if t_from is not None else 0) - 1e-9
    hi = t[0] + span * (t_to if t_to is not None else 1) + 1e-9
    window = (t >= lo) & (t <= hi)
    keep = window & valid
    if not np.any(keep):
        return None
    err = est[keep, :2] - gt[keep, :2]
    err_yaw = wrap(est[keep, 2] - gt[keep, 2])
    e = np.hypot(err[:, 0], err[:, 1])
    x = np.concatenate([err, err_yaw[:, None]], axis=1)
    nees = []
    for v, C in zip(x, cov[i[keep]]):
        nees.append(v @ np.linalg.solve(C, v) if np.all(np.isfinite(C)) and np.linalg.det(C) > 0 else np.nan)
    nees = np.array(nees)
    return dict(
        pos_rmse=float(np.sqrt(np.mean(e**2))),
        pos_median=float(np.median(e)),
        pos_p95=float(np.percentile(e, 95)),
        pos_max=float(e.max()),
        yaw_rmse=float(np.degrees(np.sqrt(np.mean(err_yaw**2)))),
        yaw_p95=float(np.degrees(np.percentile(np.abs(err_yaw), 95))),
        nees=float(np.nanmean(nees)),
        in95=float(np.nanmean(nees < 7.815)),
        stale=float(np.mean((t[keep] - field_t[i[keep]]) > max_stale)),
        coverage=float(np.mean(valid[window])),
    )


def cost(r):
    """Scalar for one score: position RMSE + 0.02 m per degree of heading RMSE, penalising stale or missing output."""
    if r is None:
        return 10.0
    return r["pos_rmse"] + 0.02 * r["yaw_rmse"] + 2.0 * r["stale"] + 2.0 * (1 - r["coverage"])


# --- Replay -----------------------------------------------------------------------------------------------------------

_FIELD_LINE = re.compile(r"FIELD ((?:-?[\d.]+(?:e[-+]\d+)? ){10}\d)")
_workers = []
_workers_lock = threading.Lock()


def overrides_yaml(params):
    """Nested yaml from {"a.b": v, "c": v}."""
    tree = {}
    for k, v in params.items():
        node = tree
        *path, leaf = k.split(".")
        for p in path:
            node = node.setdefault(p, {})
        node[leaf] = float(v)
    return yaml.safe_dump(tree, sort_keys=False)


def _acquire_worker():
    with _workers_lock:
        for k, busy in enumerate(_workers):
            if not busy:
                _workers[k] = True
                return k
        _workers.append(True)
        return len(_workers) - 1


def _release_worker(k):
    with _workers_lock:
        _workers[k] = False


def replay(recording, srif_yaml, field_yaml, timeout=900):
    """Run bin/srif/replay over a recording with a FieldLocalisationSRIF override; return the Field output.

    Each concurrent run gets its own argv[0], and so its own per-binary config directory.
    """
    k = _acquire_worker()
    try:
        argv0 = f"{REPLAY_BINARY}_{k}"
        config_dir = os.path.join(BUILD_DIR, "config", argv0)
        os.makedirs(config_dir, exist_ok=True)
        with open(os.path.join(config_dir, "FieldLocalisationSRIF.yaml"), "w") as f:
            f.write("log_level: WARN\n" + srif_yaml)
        with open(os.path.join(config_dir, "FieldDescription.yaml"), "w") as f:
            f.write(field_yaml)
        with open(NBS_PLAYBACK) as src, open(os.path.join(config_dir, "NBSPlayback.yaml"), "w") as f:
            f.write(src.read())
        proc = subprocess.run(
            [argv0, os.path.abspath(recording)],
            executable=os.path.join(BUILD_DIR, REPLAY_BINARY),
            cwd=BUILD_DIR,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout,
        )
    finally:
        _release_worker(k)
    rows = [m.split() for m in _FIELD_LINE.findall(proc.stdout.decode(errors="replace"))]
    a = np.array(rows, dtype=float).reshape(-1, 11)
    c = a[:, 4:10]
    cov = np.stack([c[:, [0, 1, 2]], c[:, [1, 3, 4]], c[:, [2, 4, 5]]], axis=1)
    return a[:, 0] * 1e-6, a[:, 1:4], cov


def field_yaml_for(d):
    """FieldDescription override for a replay: NUSim's own for NUSim recordings, else the calibrated field."""
    if "gt_t" in d:
        with open(NUSIM_FIELD_DESCRIPTION) as f:
            return f.read()
    return f"field_type: {d['field_type']}\n"


def prepare(recording):
    """Load a recording and its ground truth; mocap recordings need `./b srif calibrate` first."""
    d = load(recording)
    if "gt_t" in d:
        return d
    if "mocap" not in d:
        raise RuntimeError(f"{recording} has neither RobotPoseGroundTruth nor MotionCapture")
    if not os.path.exists(ground_truth_path(recording)):
        raise RuntimeError(f"{recording} has no {ground_truth_path(recording)}: run `./b srif calibrate` on it first")
    return attach_ground_truth(d, recording)
