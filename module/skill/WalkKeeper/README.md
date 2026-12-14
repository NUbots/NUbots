# WalkKeeper

WalkKeeper provides the Director's `Keep` task using the stock K1 velocity walk, `k1_walk_mjlab.onnx`. The C++
controller runs at 50 Hz. It projects the latency-compensated ball track to the keeper's depth in field
coordinates and strafes toward the crossing. The velocity grows with lateral position error up to
0.85 m/s and changes by at most 3 m/s². Crossings within 10 cm are already covered. A track up to 0.5 s old
can start a step. A trajectory must project inside the goal mouth (with a 10 cm margin). Two distinct camera
measurements must agree on the crossing to within 35 cm, except for a shot arriving within 0.8 s that requires
at most 15 cm of sideways extrapolation. The latter uses the measured lateral position immediately. Camera age
sets the stale-track deadline. The provider already advances the ball to publication time, so the controller
times arrival from that observation. A valid crossing can bridge another 0.25 s of missed detections, capped
at the predicted passage time. The intercept requests lateral motion. Between shots the keeper covers the angle to a stationary
ball, recentres at up to 0.55 m/s and recovers its starting depth at up to 0.45 m/s.

Start near the centre of the goal facing the pitch. The controller uses the field estimate to correct odometry
drift. It requests zero velocity when the field estimate is unlocalised or over a second old. The existing
Look task tracks the ball and Walk sends joint targets through Servos.

## Run on the K1

Build and install the Booster K1 `test-keeperwalk` role with the stock walk model and the robot's camera
calibration. Run the role from the installed robot directory.

```sh
test/keeperwalk
```

Start in PREP. Verify `Loaded walk policy` in the console and verify the ball track and localised field pose in NUsight. Select CUSTOM
to enable the walk. The role waits for mode, fresh joint feedback and firmware readiness and blends from the
measured pose. PREP releases walking control. After firmware fall recovery, reposition the robot and select
CUSTOM to resume.

## Reproduce the camera trial

Build `nusim-keeperwalk` and use the [NUSim benchmark setup](../../tools/KeeperShotBenchmark/README.md). Run
the benchmark from the NUbots checkout.

```sh
python3 tools/analysis/run_nusim_keeper_benchmark.py --role keeperwalk \
  --runtime /path/to/keeper/build --controller-image YOUR_NUBOTS_IMAGE \
  --sim /path/to/NUSim --shots 40 --seed 1 --output /tmp/walk-keeper-shots
```

Use `--walk-speed 0` for the stationary control. The gait and head tracker remain active. Set a positive cap
in m/s to test interception. Other controller parameters are in
[WalkKeeper.yaml](data/config/WalkKeeper.yaml).

## Matched 40-shot results

The old 0.16 m/s controller produced exactly the stationary walk's outcomes. On its 16 conceded shots,
the median sideways displacement from launch to the sample nearest the keeper plane was 4.5 mm. The
median lateral separation from the ball at that sample was 63 cm. Fifteen of the 16 had a camera track
meeting the old intercept conditions, with a median 0.94 s from first eligibility to that sample.

Stronger steps exposed two other problems. Odometry-only centring drifted beyond a post. Correcting lateral
position alone allowed the stock walk to creep about 1.3 m upfield over one trial. The current controller uses
the field reference, recovers depth between shots and checks the projected shot before leaving the centre.

Every row below used the same ordered seed-1 launches, the rendered camera and CPU YOLO. NUSim supplied
the field pose. Camera detections and odometry noise vary across runs. Pitch is the 95th percentile of
absolute trunk pitch. The replay column counts benchmark saves where the sampled ball and robot collision
surfaces also came within 3 cm.

| Controller | Saved | Conceded | Replay within 3 cm | Pitch | Falls | Across-goal speed on target |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Stock walk holding position | 15 | 16 | 9 | 2.48° | 0 | 0.006 m/s |
| Old C++ intercept, 0.16 m/s | 15 | 16 | 9 | 2.56° | 0 | 0.015 m/s |
| Revised C++ intercept | 18 | 14 | 12 | 3.1° | 0 | 0.249 m/s |
| Trained m100 | 18 | 14 | 15 | 7.68° | 0 | 0.299 m/s |
| Scratch-trained checkpoint 1100 | 15 | 16 | 9 | 7.61° | 0 | 0.014 m/s |

The revised walk saved shots 2, 8, 14 and 35 that standing conceded. It conceded shots 16 and 26 that standing
saved. Shot 31, which previously stopped short, became a save. On shot 14 the stationary keeper missed the
ball by 32 cm. The revised walk brought its left foot within 1.1 mm.

The scorer infers touch from a change in ball velocity and can credit deflections well away from the robot.
The 3 cm check uses sampled replay geometry and can miss contact between frames. Physical gait and save
performance on the K1 remain unmeasured.

Reproduce the geometry measurements with the exact scene used in the recording.

```sh
python3 tools/analysis/audit_keeper_reach.py /tmp/walk-keeper-shots/k1_walk_mjlab \
    /path/to/NUSim/mujoco/models/k1/k1_scene_robocup_middle.xml /tmp/keeper-reach.csv
```

[Shot 14 replay](../../tools/KeeperShotBenchmark/benchmarks/walk-intercept/shot-14.mp4) · [Trial metrics](../../tools/KeeperShotBenchmark/benchmarks/walk-intercept/camera.csv) · [Per-shot outcomes and gaps](../../tools/KeeperShotBenchmark/benchmarks/walk-intercept/shots.csv) · [Initial walk trials](../../tools/KeeperShotBenchmark/benchmarks/walk-only-seed1/camera.csv)
