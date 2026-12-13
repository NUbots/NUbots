# Keep

## Description

Runs the booster_mjlab goalkeeper policy (task `Mjlab-Goalkeeper-Clear-Amp-Flat-DA-Booster-K1`) at 50 Hz while a
`Keep` task is active, and streams its joint targets as a Director-arbitrated `Servos` subtask (CUSTOM mode), like
`skill::Walk`. The policy is trained from the K1 mjlab walk (`skill::Walk`) with the walk's AMP style reward, so it
keeps the walk's gait: it decides where to stand, how to shuffle across the goal, how to block and how to clear the
ball out of the penalty area, from the ball and its own pose relative to the goal. It is trained to stay on its feet
(no dives).

Look requests head yaw and pitch through a Director `actuation::Head` task. Keep fills the 20 arm and leg slots, and Servos adds head yaw and pitch to the CUSTOM joint packet. The policy still observes the head and its own previous raw actions.

## Usage

Add `skill::Keep` and `actuation::Servos` to the role and emit a `message::skill::Keep` task. The look skills
(`LookAtBall`) should keep the camera on the ball. `roles/nusim/keepershots.role` runs it against NUSim with
`tools::KeeperShotBenchmark`.

### Real K1 goalkeeper test

Build the dedicated role from this branch on the development machine:

```sh
./b target orinnx
./b configure --unset_roles '*' --set_roles test-goalkeeper
./b build
./b install -t -cn -u booster <ROBOT_IP>
```

The installer adds missing configs with `-cn`. On a previously deployed K1, reconcile the updated
`Sensors.yaml`, `BallLocalisation.yaml`, `Keep.yaml` and model with this build and retain the robot's camera
calibration. Set `FieldDescription.yaml` to the field you are using. From the robot's home directory run:

```sh
test/goalkeeper
```

The test role uses the original K1 walk with a lateral intercept command capped at 0.32 m/s.
Start facing the pitch near the goal centre. A tracked incoming shot can trigger a side step;
the keeper holds position between shots. The model uses the existing Keep observation layout.
For an existing install, copy `k1_goalkeeper_intercept.onnx` beside the other keeper models,
set `model_path: k1_goalkeeper_intercept.onnx` in `config/test/goalkeeper/Keep.yaml`, and merge the
`fall_recovery_custom_only: true` and `tasks.fall_recovery_priority: 3` settings into
`config/test/goalkeeper/Tester.yaml`. Perception m200 is available as `k1_goalkeeper_perception_m200.onnx` and ft m1200 as `k1_goalkeeper.onnx`.

Launch with that relative path so the configuration loader selects `config/test/goalkeeper/`. The role starts
in PREP. Tester requests Keep and the match LookAtBall / LookAround tasks after its startup delay. Check for
`Loaded goalkeeper policy` and `Keeper waiting for operator CUSTOM mode` in the console. In NUsight, verify
the camera image, the ball relative to the robot, and that the SRIF field pose places the keeper at its own goal
facing the pitch. SRIF initialises from visible landmarks. Head motion is inhibited by the firmware interface
in PREP.

With the robot supported for the first trial, select CUSTOM using the Booster mode control. Keep starts its
0.3 s blend once the firmware reports ready and joint feedback is fresh. Start with a slow roll from each side.
In CUSTOM, Tester requests FallRecovery at priority 3. On a fall, Keep pauses, GetUpPlanner detects torso tilt,
and GetUp requests firmware recovery once the robot reports it is down and can recover. The firmware gets up in
SOCCER mode. Select CUSTOM again to resume the keeper after it is upright. Select PREP to end the motion trial
and Ctrl-C to exit the role.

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
- `message::booster::BoosterModeState`
- `message::behaviour::state::Stability` (optional; FALLEN pauses the policy)

## Emits

- `message::actuation::Servos` subtask carrying the `BoosterLowCmd`
- `message::booster::BoosterMode` (CUSTOM) on start

## Dependencies

- ONNX Runtime (`utility::onnx::ONNXRuntime`)
