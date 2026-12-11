# NUSimGroundTruth

## Description

Reads the ground truth pose of the robot, the ball and every other robot published by **NUSim** over DDS and, while
`ground_truth` is enabled, emits `message::localisation::Field`, `message::localisation::Ball` and
`message::localisation::Robots` directly from it. This lets behaviour be tested in the simulator without vision or
localisation in the loop.

While ground truth is active the module emits `message::localisation::GroundTruthMode` so that `vision::Yolo` stops
running inference and the localisation modules (`localisation::FieldLocalisationNLopt`, `localisation::BallLocalisation`
and `localisation::RobotLocalisation`) stop emitting their own estimates. If no ground truth arrives for longer than `timeout`, ground truth mode is switched off again and vision
and localisation take over.

While `ground_truth` is enabled, a warning is logged when the robot pose or ball ground truth drops out, and again every
`warning_period` for as long as it stays missing, including when it has never arrived since startup.

Use this module in `roles/nusim/*` only.

## Usage

`data/config/NUSimGroundTruth.yaml` contains:

- `ground_truth`: whether to use NUSim's ground truth in place of vision and localisation. NUSim's match launcher sets
  this per robot when "Perception: Ground truth" is chosen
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

- `message::localisation::GroundTruthMode` whenever ground truth perception switches on or off
- `message::localisation::RobotPoseGroundTruth` the ground truth transform from torso {t} to field {f} space
- `message::localisation::Field` the ground truth transform from world {w} to field {f} space
- `message::localisation::Ball` the ground truth ball position and velocity in world {w} space
- `message::localisation::Robots` every other robot's ground truth position and velocity in world {w} space, with
  teammates marked

## Dependencies

- `Eigen`
- Booster Robotics SDK for the DDS channels
- NUSim publishing the ground truth topics (see NUSim's `SdkBridge/PROTOCOL.md`). Without `rt/nusim/gt/robots` (NUSim
  versions before it was added) no robots are emitted in ground truth mode
