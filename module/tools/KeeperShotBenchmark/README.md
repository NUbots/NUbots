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

## Consumes

- `message::input::NUSimGroundTruthState`

## Emits

- `message::input::NUSimBallCommand`
- `message::skill::Keep`, `message::strategy::LookAtBall`, `message::strategy::FallRecovery` tasks

## Dependencies

- NUSim (simulator only)
