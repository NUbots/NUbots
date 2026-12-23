# RLSkills

## Description

Plays the ball with mjlab K1 policies at 50 Hz. There are six skills: receive, dribble, ground kick, air kick,
directional first touch and first-time pass. Each is its own Task with its own Provider, and emits the resulting joint
position targets as a `message::actuation::Body` subtask.

The skills share a module because they share what they observe. Each was trained to take over from another with the last
three steps and the last action still in its observation, so that is kept here from one skill to the next.

## Usage

Include this module in a role and emit the Task of the skill to run:

```cpp
emit<Task>(std::make_unique<message::skill::Dribble>(Eigen::Vector2d(0.8, 0.0)));
```

The Director decides which skill runs. Every skill `Needs` the whole body, so only one that is given it steps, and a walk or
get-up that needs part of it stops or waits by priority. That goes for the head too, as the policies look for the ball
themselves: where a ball skill is requested alongside a look, give it the higher priority, or it cannot run. To go from one skill to another, emit the new Task in place of the
old one.

Keep a kick's Task until the ball has gone. For the first touch and first-time pass, the direction must be within 90° of
the direction the pass came from, which the caller has to keep to.

## Consumes

- `message::skill::Receive`, `Dribble`, `GroundKick`, `AirKick`, `FirstTouch` and `FirstPass` Tasks, all but the first
  with a ball velocity
- `message::vision::Balls` for the ball observation, or `message::localisation::Ball` while
  `message::localisation::GroundTruthMode` says it is a simulator's ground truth (`ball.source`)
- `message::input::Sensors` for joint feedback, gyro and the torso attitude (`Htw`)
- `message::behaviour::state::Stability`, steps are skipped while FALLEN
- `message::actuation::ServoTargets` (optional) the servo targets last sent to the robot, which a skill continues from
- `Sensors.yaml`'s `Hpc`, the camera's mounting on the head, to put the ball in the policies' camera frame

## Emits

- `message::actuation::Body` Task with every joint's target
- `message::booster::BoosterMode` (CUSTOM) when a skill starts, as the robot only follows servo targets in it

## Dependencies

- Director
- ONNX Runtime

## Ball skills

`data/config/BallSkills.yaml` configures them. The ONNX files are in `data/ball_skills/`, copied from mjlab's
`policies/`, the `model_<n>.onnx` of each with the real robot's gains in its metadata:

| Task         | File               | mjlab folder / checkpoint                      | Command (m/s, robot yaw frame)                      |
| ------------ | ------------------ | ---------------------------------------------- | --------------------------------------------------- |
| `Receive`    | `receive.onnx`     | `k1_receive_walk_v22` / `model_39500`          | ignored, always `(0, 0)`                            |
| `Dribble`    | `dribble.onnx`     | `k1_dribble_v30_real` / `model_42598`          | ball velocity, 0.4 to 1.8, or `(0, 0)` to hold      |
| `GroundKick` | `kick.onnx`        | `k1_kick_v14_real` / `model_43000`             | ball exit velocity, 2 to 7, within 135° (45° > 4.5) |
| `AirKick`    | `kick_air.onnx`    | `k1_kick_air_v8_pam` / `model_44091`           | as `GroundKick`, ground part; the ball rises at 30° |
| `FirstTouch` | `first_touch.onnx` | `k1_first_touch_v6_pam` / `model_27798`        | ball velocity off the touch, 0.5 to 1.2             |
| `FirstPass`  | `first_pass.onnx`  | `k1_first_touch_pass_v21_real` / `model_39500` | ball velocity off the touch, 2 to 4                 |

Commands are clamped to these ranges (`limits`).

Receive, dribble, kick and the first-time pass were trained for how the real K1 differs from the simulator: its odometry
reports x = y = 0 while our policies walk it, its camera is 0.8 to 1.25 times as late as recorded, and balls are sizes 2
to 5. The air shot and first touch are older and were trained with odometry that works.

`ball.delay` holds sightings back until they are that old, for NUSim, where they arrive sooner than on the K1.

### Ball-skill ONNX graph

`obs [1, 234] -> actions [1, 22]`, normaliser in the graph. Receive and the first-time pass take `[1, 246]`: the
[ball track](#ball-track-12-floats) follows the 234. Which one a file takes is read from the file. Joint order is `JointIndexK1`. Each file's metadata gives
the joint names (checked against `JointIndexK1`), `default_joint_pos`, `action_scale`, `joint_stiffness` and
`joint_damping`, which the module uses as they are. A file with
placeholder gains is refused.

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
- `ground_truth`: a simulator's ground truth ball while it has it on, `vision` otherwise.
  A filtered estimate is never used, as it does not say when its image was taken and has the robot's steps taken out.

### Ball track (12 floats)

Where the ball is and how it moves: a straight line fitted through its sightings of the last 0.4 s, then the same over
the last 1.2 s, carried on to now, in the robot's yaw frame. For each: `x, y` (m) and `vx, vy` (m/s), all divided by 3
and kept within ±4, the number of sightings / 10, and the age of the newest (s). It keeps the last 24 sightings, leaves
out those the ball could not have come from at 6 m/s, and starts again if the robot's heading jumps. The numbers match
mjlab's `mdp.ball_track`, which `tests/BallTrack.cpp` checks.

### Ball-skill action

`q = clamp(default_joint_pos + action_scale * action, joint_lower, joint_upper)` with the file's gains, the raw action
kept within ±30 as in training. The policy
drives the head (it was trained looking for the ball), rate limited to `head_rate_limit`. A ball skill that does not
follow another blends in from the measured pose over `handoff_blend`.

### Hand-overs

Within `handover_window` of the last servo targets, a skill continues from them with no blend: its previous action is
`(last joint position - default_joint_pos) / action_scale`, and the history starts from the current step. Going from one ball
skill to another within the window keeps the history and the previous action. The trained and tested hand-overs are walk → receive /
first touch / first-time pass, receive → dribble (ball still, within 0.2 m), walk → dribble (ball still, 0.45 to 1.1 m ahead), dribble → kick / air shot, and standing
→ kick. After a kick the robot stands and does not chase the ball.

## Logging

`DEBUG` logs the skill, command and ball observation once a second, and `TRACE` logs every step as
`BALLOBS <step> <skill> t=<s>` followed by the network input.
