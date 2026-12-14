# KeeperShotBenchmark

## Description

Rolls shots at the goalkeeper in NUSim over `rt/nusim/ball_command` (through `input::NUSimGroundTruth`) and scores each
shot against NUSim's ground truth. It drives the keeper the way `purpose::Goalie` does while defending: a `Keep`
task, `LookAtBall`, and `FallRecovery`.

Each shot places the ball `distance` m from the goal centre at `angle` off the field axis, holds it for `hold_time`
s, then rolls it at a point on the goal line. The outcome is one of `saved` (on target, touched, no goal),
`conceded`, `stopped` (on target, untouched, stopped short), `post`, or `wide`. A touch is a turn in the ball's
direction or a speed-up. Every shot goes to `csv_path`, and the totals are logged after each shot and at the end.

## Usage

```sh
# NUSim (keeper in front of the -x goal), optionally recording for tools/render_nusim_recording.py
./b run sim/soccer --headless --keyframe goalie --record <file>
# NUbots
./b run nusim/keepershots
```

### Paired camera benchmark

Build the `nusim-keeperball` role on the generic Booster target and `sim/soccer` in NUSim.
Run from the NUbots checkout on a Linux Docker host with Python 3 and PyYAML. Pass a host-visible
NUbots runtime directory containing the built `bin/`, configuration and model assets, plus the
matching NUbots Docker image. The simulator uses the local `k1sim:latest` image.

```sh
python3 tools/analysis/run_nusim_keeper_benchmark.py --runtime /path/to/keeper/build \
    --controller-image YOUR_NUBOTS_IMAGE --sim /path/to/NUSim --shots 40 --seed 1
```

Each policy starts in a fresh simulator on the M-field. The ball comes from the rendered head
camera, CPU YOLO and BallLocalisation. Field pose comes from simulator ground truth. The runner
checks the ordered launch positions, targets and speeds for both policies. Use `--role keepershots`
for ground-truth ball observations. Pass `--model` once per ONNX to compare other policies.

With seed 1, m100 saved 18 and conceded 14 (56.3% contested). V3 saved 12 and conceded 19 (38.7%).
Neither fell during or between shots. The 95th percentile of absolute trunk pitch was 7.7° for
m100 and 6.4° for v3. These runs used NUSim `37f2b3fd806` and the keeper runtime from `39ca8169485`.
[Camera results](benchmarks/save-only-seed1/camera.csv) · [Ground-truth results](benchmarks/save-only-seed1/ground-truth.csv) · [Matched shot replay](benchmarks/save-only-seed1/shot-02.mp4)

## Consumes

- `message::input::NUSimGroundTruthState`

## Emits

- `message::input::NUSimBallCommand`
- `message::skill::Keep`, `message::strategy::LookAtBall`, `message::strategy::FallRecovery` tasks

## Dependencies

- NUSim (simulator only)
