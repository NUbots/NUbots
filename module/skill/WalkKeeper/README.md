# WalkKeeper

WalkKeeper provides the Director's `Keep` task using the stock K1 velocity walk, `k1_walk_mjlab.onnx`. The C++
controller runs at 50 Hz. It accepts a recent camera ball track from BallLocalisation, transforms it into the
robot's heading frame and projects the ball to the plane through the keeper. For an incoming shot within two
seconds, it requests a lateral velocity based on the crossing distance and time remaining. A centre deadband,
speed limit and acceleration limit constrain the step. Forward velocity stays zero.

Start near the centre of the goal facing the pitch. The controller records this stance in local odometry,
corrects yaw drift and moves slowly back toward the starting lateral position between shots. Resuming CUSTOM
establishes a new starting stance. Ball interception and the return depend on odometry quality. The existing
Look task tracks the ball and Walk sends joint targets through Servos.

## Run on the K1

Build and install the Booster K1 `test-keeperwalk` role with the stock walk model and the robot's camera
calibration. Run the role from the installed robot directory.

```sh
test/keeperwalk
```

Start in PREP. Verify `Loaded walk policy` in the console and check the ball track in NUsight. Select CUSTOM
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

## Results on the matched 40 shots

Each controller received the same seed-1 launches with a rendered camera, CPU YOLO and BallLocalisation.
The NUSim role used simulator field pose. WalkKeeper uses local odometry to hold its starting stance.
All runs had zero falls. Pitch is the 95th percentile of absolute trunk pitch over the run.

| Controller | Saved | Conceded | Pitch | Peak heading error during flight |
| --- | ---: | ---: | ---: | ---: |
| Stock walk holding position | 15 | 16 | 2.48° | 11.85° |
| C++ intercept at 0.32 m/s | 10 | 20 | 2.66° | 53.77° |
| With heading correction and return at 0.32 m/s | 10 | 21 | 2.93° | 9.53° |
| With heading correction and return at 0.16 m/s (default) | 15 | 16 | 2.56° | 9.23° |
| Trained m100 | 18 | 14 | 7.68° | — |

The default matched the stationary control on every shot, including four stopped short, one post and four wide.
Heading correction reduced yaw drift, but the active baseline has yet to demonstrate additional saves. These
results cover one launch set in simulation. The hardware role has been built and its operator-mode transitions
checked with synthetic feedback. Physical gait and save performance still need measurement on the K1.

[Walk metrics](../../tools/KeeperShotBenchmark/benchmarks/walk-only-seed1/camera.csv) · [Per-shot outcomes](../../tools/KeeperShotBenchmark/benchmarks/walk-only-seed1/shots.csv) · [Trained policy metrics](../../tools/KeeperShotBenchmark/benchmarks/save-only-seed1/camera.csv)
