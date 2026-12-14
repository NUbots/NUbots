"""Measure the closest sampled ball-to-keeper collision surface gap for each NUSim shot."""

import argparse
import csv
from pathlib import Path

import mujoco
import numpy as np

from render_nusim_recording import quat_to_mat, read_frames


def audit(run, scene):
    with (run / "shots.csv").open() as file:
        shots = list(csv.DictReader(file))
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    ball = model.geom("ball").id
    trunk = model.body("Trunk").id
    bodies = model.geom_bodyid
    geoms = [
        g
        for g, body in enumerate(bodies)
        if model.body_rootid[body] == trunk
        and (
            (model.geom_contype[g] & model.geom_conaffinity[ball])
            or (model.geom_conaffinity[g] & model.geom_contype[ball])
        )
    ]
    frames = list(read_frames(run / "replay.rcs"))
    if not geoms or not frames or frames[0][1].shape[0] != model.nbody:
        raise ValueError("Replay and collision scene do not match")
    poses = np.stack([p for _, p in frames])
    xy = poses[:, bodies[ball], :2]
    places = np.flatnonzero(np.linalg.norm(np.diff(xy, axis=0), axis=1) > 0.5) + 1
    if len(places) != len(shots):
        raise ValueError("Replay placement count does not match shot count")
    geometry_rotations = quat_to_mat(model.geom_quat)
    results = []
    for shot, start, end in zip(shots, places, [*places[1:], len(poses)], strict=True):
        start_xy = [float(shot[k]) for k in ("start_x", "start_y")]
        finish_xy = [float(shot[k]) for k in ("ball_x", "ball_y")]
        trajectory = xy[start:end]
        if np.linalg.norm(trajectory[0] - start_xy) > 0.1:
            raise ValueError(f"Unexpected placement for shot {shot['shot']}")
        moving = np.flatnonzero(np.linalg.norm(trajectory - start_xy, axis=1) > 0.02)
        if not moving.size:
            raise ValueError(f"No launch for shot {shot['shot']}")
        launch = start + moving[0]
        # Use the scored endpoint to exclude later contacts during the rest before the next shot.
        distance = np.linalg.norm(xy[launch:end] - finish_xy, axis=1)
        if distance.min() > 0.15:
            raise ValueError(
                f"Could not match the scored endpoint for shot {shot['shot']}"
            )
        # Stop at the first visit when a ball remains at the same endpoint through the rest.
        at_endpoint = np.flatnonzero(distance <= max(0.025, distance.min() + 0.005))
        # Include the neighbouring replay sample around the scored endpoint.
        stop = min(end, launch + int(at_endpoint[0]) + 2)
        best_gap = float("inf")
        best_body = None
        for pose in poses[launch:stop]:
            rot = quat_to_mat(pose[:, 3:].astype(float))[bodies]
            data.geom_xpos[:] = pose[bodies, :3] + np.einsum(
                "nij,nj->ni", rot, model.geom_pos
            )
            data.geom_xmat[:] = (rot @ geometry_rotations).reshape(-1, 9)
            for geom in geoms:
                gap = mujoco.mj_geomDistance(model, data, ball, geom, 20.0, None)
                if gap < best_gap:
                    best_gap, best_body = gap, model.body(bodies[geom]).name
        results.append(
            {
                "shot": shot["shot"],
                "outcome": shot["outcome"],
                "min_sampled_gap_m": round(best_gap, 4),
                "nearest_body": best_body,
            }
        )
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    rows = audit(args.run, args.scene)
    with args.output.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
