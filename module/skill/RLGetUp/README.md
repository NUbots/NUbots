# RLGetUp

## Description

Runs an mjlab K1 get-up policy at 50 Hz and emits the resulting joint position targets as a
Director-arbitrated `message::actuation::Servos` subtask, which `platform::Booster::HardwareIO` forwards to the Booster
SDK `rt/joint_ctrl` topic (honoured only in CUSTOM mode).

The policy is trained on falls in any orientation, so it runs for every fall. The firmware get-up (the SDK's `GetUp()`
RPC, as in `skill::GetUp`) is only used if the policy fails to load and `firmware_fallback` is set.

`skill::GetUp` (firmware only) and `skill::SimK1GetUp` (the older mujoco_playground policy, NUSim only) are
alternatives. A role should include exactly one of the three.

## Usage

Include this module in a role with `actuation::Servos` and emit a `message::skill::GetUp` Task, e.g. through
`planning::GetUpPlanner`.

## Consumes

- `message::skill::GetUp` Task
- `message::input::Sensors` for joint feedback, gyro and the torso attitude (`Htw`)
- `message::booster::BoosterFallDownState` (optional) for the firmware get-up
- `message::booster::BoosterModeState` (optional) to request CUSTOM mode until the robot is in it

## Emits

- `message::actuation::Servos` Task (22 motors, SDK `JointIndexK1` serial order)
- `message::booster::BoosterMode` (CUSTOM) when the policy get-up starts
- `message::booster::BoosterGetUp` for the firmware get-up, if the policy failed to load
- `message::behaviour::state::Stability`, FALLEN when the policy get-up starts and STANDING when either get-up
  finishes
- `message::localisation::ResetFieldLocalisation` when either get-up finishes

## Dependencies

- Director
- `input::Sensors`
- ONNX Runtime

## Policy

The shipped checkpoint (`data/k1_getup_mjlab.onnx`) is trained in mjlab on falls in any orientation, run
`2026-12-14_11-58-00_getup_any`. mjlab's metadata props, which `onnx.load(path).metadata_props` reads, record the run,
gains, default pose and action scale.

Training capped every joint's effort limit at 60 N·m (Booster's published peak torque) and penalised knee and hip
torque above 30 N·m, hard ground impacts and leaving the ground. The action scale still comes from the uncapped model
limits, so the config below is unchanged by the cap.

The policy observes and drives the 20 arm and leg joints. The head is held at the default pose with the head gains, as
in training.

### ONNX graph

| Tensor | Name      | Shape     | Type      |
| ------ | --------- | --------- | --------- |
| Input  | `obs`     | `[1, 66]` | `float32` |
| Output | `actions` | `[1, 20]` | `float32` |

The observation normaliser is part of the graph, so the module applies none. Actions are not clipped.

### Observation (66 floats)

One frame, with no history, and no scaling or clipping.

| Offset | Count | Field                               | Notes                                                    |
| ------ | ----- | ----------------------------------- | -------------------------------------------------------- |
| 0      | 3     | Angular velocity (gyro), body frame | rad/s, from `Sensors::gyroscope`                         |
| 3      | 3     | Projected gravity, body frame       | world `(0, 0, -1)` rotated by `Sensors::Htw`             |
| 6      | 20    | `q - default_pose`                  | rad                                                      |
| 26     | 20    | `dq`                                | rad/s                                                    |
| 46     | 20    | Last action                         | raw network output, before scaling and joint-range clamp |

### Joint order

The policy's joint order is `JointIndexK1` without the head, so `policy_joints` is `2..21`. (The mjlab model renames
some joints, e.g. `ALeft_Shoulder_Pitch`, to fix its joint order. The order is the same.)

### Action (20 floats)

```
q_cmd[j] = clamp(default_pose[j] + action_scale_joint[j] * action[j], joint_lower[j], joint_upper[j])
```

- `default_pose` is the mjlab K1 `HOME_KEYFRAME`, the same as the walk's.
- `action_scale_joint[j] = 0.25 * effort_limit[j] / kp[j]`.
- `kp` and `kd` are the training-time actuator gains, the same as the walk's.
- The joint ranges are the mjlab `k1.xml` ranges, wider than the walk's clamp: getting up uses the full hip pitch and
  knee range.

There is no blend into the first target: training starts the policy from an arbitrary lying pose and applies its first
action directly.

### Starting and finishing

- The policy starts from whatever orientation the robot fell in, with no check of the fall direction.
- The get-up is done once the robot is upright, both knees are flexed less than `knee_extended_angle` and the gyro is
  settled, all held for `upright_time`. Attitude alone would finish mid-rise.
- Training episodes are 10 s. After `episode_timeout` without standing the policy restarts from a fresh state.

In simulation (mjlab play environment, no assist force or pushes) the robot is at full height about 0.6 s after
starting, with the torso turning at up to about 8 rad/s, and the standing check passes after about 2 s.

## Logging

- `log_level: DEBUG` graphs the projected gravity, the standing check and the estimated torque of each leg's joints
  (`RLGetUp torque/left leg` and `RLGetUp torque/right leg`, where `s0` to `s5` are hip pitch, hip roll, hip yaw, knee,
  ankle pitch and ankle roll). The torque is the SDK's `tau_est`, which reaches `Sensors` as the servo
  `present_torque`.
- `log_level: TRACE` logs every tick as `GETUPOBS <tick>` followed by the observation.
