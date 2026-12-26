# NUSimGroundTruth

## Description

Reads the true pose of the robot and the ball published by **NUSim** over DDS (`rt/nusim/gt/robot` and
`rt/nusim/gt/ball`, `nav_msgs/Odometry` in NUSim's world frame) and publishes them in the robot's field frame as
`message::localisation::RobotPoseGroundTruth` and `message::localisation::BallGroundTruth`.

These are the standard ground truth messages, so subscribers handle them the same way whatever their source. This
module only publishes ground truth; whether it is used is up to the subscribers.

A warning is logged when either feed drops out, and again every `warning_period` for as long as it stays missing,
including when it has never arrived since startup.

Use this module in `roles/nusim/*` only.

## Usage

`data/config/NUSimGroundTruth.yaml` contains:

- `attacks_positive_x`: whether this robot's team attacks the +x goal of NUSim's world frame, which sets the yaw to
  this robot's field frame {f}. NUSim's match launcher sets it with `NUSIM_ATTACKS_POSITIVE_X`.
- `timeout`: a feed with no message for this long (in seconds) is reported missing
- `warning_period`: how often (in seconds) the missing feed warning repeats, and how long after startup a feed that has
  never arrived is first reported

## Emits

- `message::localisation::RobotPoseGroundTruth` the true transform from torso {t} to field {f} space
- `message::localisation::BallGroundTruth` the true ball position and velocity in field {f} space

## Dependencies

- `Eigen`
- Booster Robotics SDK for the DDS channels
- NUSim publishing the ground truth topics (see NUSim's `SdkBridge/PROTOCOL.md`)
