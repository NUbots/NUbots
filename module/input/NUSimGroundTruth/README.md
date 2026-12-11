# NUSimGroundTruth

## Description

Reads the ground truth pose of the robot, the ball and every other robot published by **NUSim** over DDS. Each of
three perception channels can come from it instead of vision and localisation, independently:

| Channel  | Emits                           | Stands down                            |
| -------- | ------------------------------- | -------------------------------------- |
| `field`  | `message::localisation::Field`  | `localisation::FieldLocalisationNLopt` |
| `ball`   | `message::localisation::Ball`   | `localisation::BallLocalisation`       |
| `robots` | `message::localisation::Robots` | `localisation::RobotLocalisation`      |

The module tells the others which channels are on with `message::localisation::GroundTruthMode`. `vision::Yolo` stops
running inference once all three are on, as nothing then uses its detections. This lets behaviour be tested in the
simulator without some or all of perception in the loop.

A channel falls back to vision and localisation while its ground truth is missing for longer than `timeout`. The ball
and the robots are placed relative to this robot, so they need its pose too. A warning is logged when a wanted feed
drops out, and again every `warning_period` for as long as it stays missing, including when it has never arrived since
startup.

The channels can be changed during a game: NUSim's match launcher points `perception_file` at a file in the robot's
container and rewrites it when they are changed in its viewer. The module checks it every second.

Use this module in `roles/nusim/*` only.

## Usage

`data/config/NUSimGroundTruth.yaml` contains:

- `ground_truth`: which channels (`field`, `ball`, `robots`) come from NUSim's ground truth instead of vision and
  localisation. NUSim's match launcher sets these per robot
- `perception_file`: a YAML file with the same `ground_truth` channels, which override the ones above while it
  exists. Checked every second, as it is outside `config/`. Empty for none
- `robot_topic`: DDS topic for the robot's ground truth pose (`nav_msgs/Odometry` in NUSim's world frame). Only read at
  startup
- `ball_topic`: DDS topic for the ball's ground truth position and velocity (`nav_msgs/Odometry` in NUSim's world
  frame). Only read at startup
- `robots_topic`: DDS topic for every robot's ground truth (`nav_msgs/Odometry` in NUSim's world frame, one sample per
  robot, `child_frame_id` `"team<team_id>/player<player_id>"`). Only read at startup
- `world_to_field_yaw`: yaw from NUSim's world frame to this robot's field frame {f}, which has our own goal on +x
- `timeout`: ground truth older than this (in seconds) is treated as missing
- `teammate_timeout`: how long (in seconds) a teammate's last team message counts. Teammates are only marked active,
  with the purpose from that message, while it does
- `warning_period`: how often (in seconds) the missing ground truth warning repeats, and how long after startup ground
  truth that has never arrived is first reported

## Consumes

- `message::input::Sensors` uses the odometry transform from world {w} to torso {t} to compute where the field is in
  world space, and the camera transform for the ball and robot messages
- `message::support::GlobalConfig` for this robot's team and player number, to tell teammates apart and leave itself
  out of the robots
- `message::input::RoboCup` for teammates' purposes, as `localisation::RobotLocalisation` uses them

## Emits

- `message::localisation::GroundTruthMode` whenever a channel switches between ground truth and perception
- `message::localisation::RobotPoseGroundTruth` the ground truth transform from torso {t} to field {f} space, while any
  channel is on
- `message::localisation::Field` the ground truth transform from world {w} to field {f} space (`field`)
- `message::localisation::Ball` the ground truth ball position and velocity in world {w} space (`ball`)
- `message::localisation::Robots` every other robot's ground truth position and velocity in world {w} space, with
  teammates marked (`robots`)

## Dependencies

- `Eigen`
- Booster Robotics SDK for the DDS channels
- NUSim publishing the ground truth topics (see NUSim's `SdkBridge/PROTOCOL.md`). Without `rt/nusim/gt/robots` (NUSim
  versions before it was added) the `robots` channel stays on Yolo and robot localisation
