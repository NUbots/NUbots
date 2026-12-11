"""Render a NUSim recording (sim/soccer --record, RCSSMJR1) to mp4 clips, one per shot.

Usage (needs mujoco and mediapy; MUJOCO_GL=egl for headless):
    python tools/analysis/render_nusim_recording.py <recording.rcs> <NUSim>/mujoco/models/k1/k1_scene_robocup_middle.xml <out_dir>

Each pose frame carries every body's world pose (xpos, xquat). Geometry comes from the same
scene XML NUSim loaded, so the body order matches. A shot starts when the ball is teleported
(the benchmark places it); each clip runs from that placement to the next one.
"""

import argparse
import struct
from pathlib import Path

import mediapy
import mujoco
import numpy as np


def read_frames(path: Path):
    data = path.read_bytes()
    assert data[:8] == b"RCSSMJR1", "not a NUSim recording"
    i = 8
    while i + 5 <= len(data):
        kind = data[i]
        (length,) = struct.unpack_from("<I", data, i + 1)
        payload = data[i + 5 : i + 5 + length]
        i += 5 + length
        if len(payload) < length:
            break
        if kind != 1:
            continue
        _, _scene, t, nbody, _ = struct.unpack_from("<IIdII", payload, 0)
        poses = np.frombuffer(payload, dtype=np.float32, count=nbody * 7, offset=24).reshape(nbody, 7)
        yield t, poses


def quat_to_mat(q):
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.stack(
        [
            1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
            2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
            2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
        ],
        axis=-1,
    ).reshape(q.shape[:-1] + (3, 3))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("recording", type=Path)
    ap.add_argument("scene", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--goal-x", type=float, default=-7.0)
    ap.add_argument("--every", type=int, default=1, help="keep every n-th pose frame")
    ap.add_argument("--max-clips", type=int, default=12)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    model = mujoco.MjModel.from_xml_path(str(args.scene))
    model.vis.global_.offwidth = max(model.vis.global_.offwidth, args.width)
    model.vis.global_.offheight = max(model.vis.global_.offheight, args.height)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    ball = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "ball")
    geom_body = model.geom_bodyid
    geom_rot = quat_to_mat(model.geom_quat)
    renderer = mujoco.Renderer(model, args.height, args.width)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = (args.goal_x + 1.0, 0.0, 0.35)
    cam.distance = 5.5
    cam.azimuth = 200.0
    cam.elevation = -20.0
    opt = mujoco.MjvOption()

    frames = list(read_frames(args.recording))
    print(f"{len(frames)} pose frames, {frames[-1][0] - frames[0][0]:.1f} s")
    if frames[0][1].shape[0] != model.nbody:
        raise SystemExit(f"recording has {frames[0][1].shape[0]} bodies, scene has {model.nbody}")

    # Shot boundaries: the ball jumps more than 0.5 m between consecutive frames
    ball_xy = np.array([p[ball, :2] for _, p in frames])
    jumps = np.where(np.linalg.norm(np.diff(ball_xy, axis=0), axis=1) > 0.5)[0] + 1
    bounds = list(jumps) + [len(frames)]
    print(f"{len(jumps)} shots found")

    def render(poses):
        pos = poses[:, :3].astype(np.float64)
        quat = poses[:, 3:].astype(np.float64)
        rot = quat_to_mat(quat)
        data.xpos[:] = pos
        data.xquat[:] = quat
        data.xmat[:] = rot.reshape(-1, 9)
        data.geom_xpos[:] = pos[geom_body] + np.einsum("nij,nj->ni", rot[geom_body], model.geom_pos)
        data.geom_xmat[:] = np.einsum("nij,njk->nik", rot[geom_body], geom_rot).reshape(-1, 9)
        renderer.update_scene(data, camera=cam, scene_option=opt)
        return renderer.render()

    dt = float(np.median(np.diff([t for t, _ in frames])))
    fps = max(1, int(round(1.0 / dt / args.every)))
    print(f'source {1.0 / dt:.1f} Hz -> {fps} fps')
    for k, (a, b) in enumerate(zip(bounds[:-1], bounds[1:])):
        if k >= args.max_clips:
            break
        imgs = [render(frames[j][1]) for j in range(a, b, args.every)]
        path = args.out / f"shot_{k + 1:02d}.mp4"
        mediapy.write_video(str(path), imgs, fps=fps)
        print(f"wrote {path} ({len(imgs) / fps:.1f} s)")


if __name__ == "__main__":
    main()
