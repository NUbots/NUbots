# Keep

## Description

Runs the booster_mjlab goalkeeper policy (task `Mjlab-Goalkeeper-Clear-Amp-Flat-DA-Booster-K1`) at 50 Hz while a
`Keep` task is active, and streams its joint targets as a Director-arbitrated `Servos` subtask (CUSTOM mode), like
`skill::Walk`. The policy is trained from the K1 mjlab walk (`skill::Walk`) with the walk's AMP style reward, so it
keeps the walk's gait: it decides where to stand, how to shuffle across the goal, how to block and how to clear the
ball out of the penalty area, from the ball and its own pose relative to the goal. It is trained to stay on its feet
(no dives).

The head follows `BoosterHeadRot` (the look skills), as in training.

## Usage

Add `skill::Keep` and `actuation::Servos` to the role and emit a `message::skill::Keep` task. The look skills
(`LookAtBall`) should keep the camera on the ball. `roles/nusim/keepershots.role` runs it against NUSim with
`tools::KeeperShotBenchmark`.

## Observation (88 floats, the training contract)

| Offset | Size | Field | Source |
|---|---|---|---|
| 0 | 3 | gyro, body frame | `Sensors.gyroscope` |
| 3 | 3 | projected gravity (upright = `(0, 0, -1)`) | `RawSensors.imu_rpy` (`gravity_from_imu`), else `Sensors.Htw` |
| 6 | 22 | `q - default_pose` (JointIndexK1 order, head included) | servo `present_position` |
| 28 | 22 | `dq` | servo `present_velocity` |
| 50 | 22 | last action (raw network output) | previous tick |
| 72 | 3 | velocity command | always zero |
| 75 | 2 | ball xy in the robot heading frame / 3 m, clipped to +-2 | `Sensors.Hrw * Ball.rBWw` |
| 77 | 6 | ball estimates from 5, 10 and 15 ticks ago (0.1/0.2/0.3 s), each through the *current* `Hrw` | 50 Hz ring of world-frame estimates |
| 83 | 5 | robot pose in the goal frame `[x, y, sin yaw, cos yaw, valid]` | `Field.Hfw`, `FieldDescription` |

- Keep uses the image-time UKF ball estimate. Between updates it advances the position with the filtered
  velocity for up to `ball.prediction_horizon` seconds from receipt, then holds that position. Each tick transforms
  the estimate through current odometry. Set the horizon to zero to hold measurements, or enable
  `ball.use_vision_balls` to compare with raw detections. The default ignores teammate-only estimates.
- The goal frame has its origin at our goal-line centre, +x into the field, +y to the keeper's left when facing the
  field. With NUbots' field frame (+x towards our goal, goal line at `field_length / 2`):
  `x = L/2 - x_f`, `y = -y_f`, `yaw = yaw_f + pi`.
- While the field is not localised (or `Field` is older than `field_timeout`) the five pose inputs are all zero,
  which training also produces.

Gains, action scales, the default pose and joint limits are the walk's (`Keep.yaml` copies them from `Walk.yaml`).

## Consumes

- `message::skill::Keep` task
- `message::input::Sensors`, `message::platform::RawSensors`
- `message::localisation::Ball`, `message::localisation::Field`, `message::support::FieldDescription`
- `message::booster::BoosterHeadRot`, `message::booster::BoosterModeState`
- `message::behaviour::state::Stability` (optional; FALLEN pauses the policy)

## Emits

- `message::actuation::Servos` subtask carrying the `BoosterLowCmd`
- `message::booster::BoosterMode` (CUSTOM) on start

## Dependencies

- ONNX Runtime (`utility::onnx::ONNXRuntime`)
