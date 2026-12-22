# RLSkills

## Description

Runs the mjlab K1 policies at 50 Hz and emits the resulting joint position targets as a Director-arbitrated
`message::actuation::Servos` subtask, which `platform::Booster::HardwareIO` forwards to the Booster SDK
`rt/joint_ctrl` topic (honoured only in CUSTOM mode):

- the velocity-tracking walk, for the `message::skill::Walk` task, exactly as [`skill::Walk`](../Walk/README.md) runs it
- the six ball skills from mjlab's `brooker/jogaMIT` branch (receive, dribble, ground kick, air shot, directional first
  touch, first-time pass), for the `message::skill::BallSkill` task. See [Ball skills](#ball-skills).

Both run in the one reactor, so a switch between the walk and a ball skill continues from the joint targets last sent,
and a switch between ball skills keeps their shared observation history, as mjlab's controller interface asks.

The walk itself is `utility::skill::WalkReactor`, the base class this module shares with `skill::Walk`. Its settings and
policy are `skill::Walk`'s `Walk.yaml` and `k1_walk_mjlab.onnx`, which the build copies in for this module too, so there
is one copy to retune.

## Usage

Include this module in a role with `actuation::Servos`, **instead of** `skill::Walk`, `skill::BoosterWalk` or
`skill::SimK1Walk`: they all provide `message::skill::Walk`. A role that only walks can use `skill::Walk`.

Emit a `message::skill::Walk` Task, or a `message::skill::BallSkill` Task to run a ball skill. Emit only one of the two
at a time (remove the other with a null task), as both drive the servos.

## Consumes

- `message::skill::Walk` Task with the target velocity
- `message::skill::BallSkill` Task with the skill and its ball velocity command
- `message::vision::Balls` for the ball skills' ball observation, or `message::localisation::Ball` while
  `message::localisation::GroundTruthMode` says it is NUSim's ground truth (`BallSkills.yaml` `ball.source`)
- `Sensors.yaml`'s `Hpc`, the camera's mounting on the head, to put the ball in the policies' camera frame
- `message::input::Sensors` for joint feedback, gyro and the torso attitude (`Htw`)
- `message::behaviour::state::Stability`, ticks are skipped while FALLEN, when the get-up skill owns the servos
- `message::booster::BoosterHeadRot` for the head targets (unless `head.policy_controlled`)
- `message::booster::BoosterModeState` (optional) to request CUSTOM mode until the robot is in it

## Emits

- `message::actuation::Servos` Task (22 motors, SDK `JointIndexK1` serial order)
- `message::booster::BoosterMode` (CUSTOM) when the walk task starts
- `message::behaviour::state::WalkState`

## Dependencies

- Director
- `input::Sensors`
- ONNX Runtime
- `skill::Walk`'s data files (not the module)

## Ball skills

`data/config/BallSkills.yaml` configures them. The ONNX files are in `data/ball_skills/`, copied from mjlab's
`policies/`, the `model_<n>.onnx` of each with the real robot's gains in its metadata:

| `BallSkill::Type` | File               | mjlab folder / checkpoint                      | Command (m/s, robot yaw frame)                      |
| ----------------- | ------------------ | ---------------------------------------------- | --------------------------------------------------- |
| `RECEIVE`         | `receive.onnx`     | `k1_receive_walk_v22` / `model_39500`          | ignored, always `(0, 0)`                            |
| `DRIBBLE`         | `dribble.onnx`     | `k1_dribble_v30_real` / `model_42598`          | ball velocity, 0.4 to 1.8, or `(0, 0)` to hold      |
| `KICK`            | `kick.onnx`        | `k1_kick_v14_real` / `model_43000`             | ball exit velocity, 2 to 7, within 135° (45° > 4.5) |
| `KICK_AIR`        | `kick_air.onnx`    | `k1_kick_air_v8_pam` / `model_44091`           | as `KICK`, ground part; the ball rises at 30°       |
| `FIRST_TOUCH`     | `first_touch.onnx` | `k1_first_touch_v6_pam` / `model_27798`        | ball velocity off the touch, 0.5 to 1.2             |
| `FIRST_PASS`      | `first_pass.onnx`  | `k1_first_touch_pass_v21_real` / `model_39500` | ball velocity off the touch, 2 to 4                 |

Commands are clamped to these ranges (`limits`). For the first touch and first-time pass the direction must also be
within 90° of the direction the pass came from, which the caller has to keep to.

Receive, dribble, kick and the first-time pass were trained for how the real K1 differs from the simulator: its odometry
reports x = y = 0 while our policies walk it, its camera is 0.8 to 1.25 times as late as recorded, and balls are sizes 2
to 5. The air shot and first touch are older and were trained with odometry that works.

### Ball-skill ONNX graph

`obs [1, 234] -> actions [1, 22]`, normaliser in the graph. Receive and the first-time pass take `[1, 246]`: the
[ball track](#ball-track-12-floats) follows the 234. Which one a file takes is read from the file. Joint order is `JointIndexK1`. Each file's metadata gives
the joint names (checked against `JointIndexK1`), `default_joint_pos`, `action_scale`, `joint_stiffness` and
`joint_damping`, which the module uses as they are (placeholder gains, kp 1 / kd 0, fall back to `fallback_kp/kd`).

### Ball-skill observation (234 floats)

Seven terms, each over the last three control steps **oldest first**, concatenated term by term. The first step after
a start or a fall fills the history by repeating itself.

| Term                | Per step | Definition                                                         |
| ------------------- | -------- | ------------------------------------------------------------------ |
| `base_ang_vel`      | 3        | `Sensors::gyroscope`                                               |
| `projected_gravity` | 3        | world `(0, 0, -1)` rotated by `Sensors::Htw`                       |
| `joint_pos`         | 22       | `q - default_joint_pos`                                            |
| `joint_vel`         | 22       | `dq`                                                               |
| `actions`           | 22       | previous raw output                                                |
| `command`           | 2        | ball velocity command, robot yaw frame, after clamping             |
| `ball`              | 4        | `(x, y, z, visible)` in the policies' head camera frame, see below |

The policies' camera frame is the head pitch link frame (`Head_2`: x forward, y left, z up) with its origin moved by
`camera.offset`. A sighting is kept as x, y from the torso when its image was taken, in the world's axes, and its height.
It is put in that frame from where the torso is now with `Sensors::Hcw` and `Sensors.yaml`'s `Hpc`, so the robot's
turning since the image is taken out and its steps are not, whether or not odometry works. That is how the policies were
trained; with the steps taken out as well, the dribble fails. It counts as visible if it is younger than `ball.max_age`
and inside the symmetric 106.2° × 95° field of view and range. Otherwise the last sighting is repeated with
`visible = 0`; before the first one it is `(0.5, 0, -0.8, 0)`.

`ball.source` picks the estimate:

- `vision`: the `vision::Balls` detection nearest the camera, its ray put on the ball centre (the plane at the ball's
  radius). Closest to training, which used noisy per-frame detections.
- `ground_truth`: NUSim's ground truth ball while `input::NUSimGroundTruth` has it on, `vision` otherwise.
  `localisation::BallLocalisation`'s estimate is never used, as it does not say when its image was taken and has the
  robot's steps taken out.

### Ball track (12 floats)

Where the ball is and how it moves: a straight line fitted through its sightings of the last 0.4 s, then the same over
the last 1.2 s, carried on to now, in the robot's yaw frame. For each: `x, y` (m) and `vx, vy` (m/s), all divided by 3
and kept within ±4, the number of sightings / 10, and the age of the newest (s). It keeps the last 24 sightings, leaves
out those the ball could not have come from at 6 m/s, and starts again if the robot's heading jumps. The numbers match
mjlab's `mdp.ball_track`, which `tests/BallSkill.cpp` checks.

### Ball-skill action

`q = clamp(default_joint_pos + action_scale * action, joint_lower, joint_upper)` with the file's gains, the raw action
kept within ±30 as in training. The policy
drives the head (it was trained looking for the ball), rate limited to `head_rate_limit`. A ball skill that does not
follow the walk blends in from the measured pose over `handoff_blend`.

### Hand-overs

Within `handover_window` of the other policy's last targets, the walk and the ball skills continue from them with no
blend: the new policy's previous action is `(last target - its default) / its scale`, and the ball skills' history
starts from the current step (mjlab `CONTROLLER_INTERFACE.md` section 4). Switching between ball skills (changing the
task's type, or another task taking over within the window, such as from the dribble planner's to a kick) keeps the
history and the previous action. The trained and tested hand-overs are walk → receive /
first touch / first-time pass, receive → dribble (ball still, within 0.2 m), walk → dribble (ball still, 0.45 to 1.1 m ahead), dribble → kick / air shot, and standing
→ kick. After a kick the robot stands and does not chase the ball.

## Logging

`log_level` in `Walk.yaml` covers the whole module. The walk logs as `skill::Walk`'s README describes. For the ball
skills, `DEBUG` logs the skill, command and ball observation once a second, and `TRACE` logs every tick as
`BALLOBS <tick> <skill> t=<s>` followed by the network input.
