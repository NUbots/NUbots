# BallLocalisation

## Description

This module takes in a list of vision balls, uses the ball measurement closest to our current estimate and applies an
Unscented Kalman Filter to estimate the balls position and velocity in world space.

## Usage

Include this module to allow the robot to estimate the balls position and velocity.

## Consumes

- `message::vision::Balls` uses the ball position estimate from vision
- `message::input::Sensors` uses sensors to compute transform from camera {c} to torso space {t}
- `message::support::FieldDescription` uses field description to obtain height of ball off the ground
- `message::localisation::BallGroundTruth` and `RobotPoseGroundTruth` (optional) are always compared against the
  estimate, and the true ball is emitted as `Ball` in its place while `use_ground_truth` is on and it has arrived within
  `ground_truth_timeout`

## Emits

- `message::localisation::Ball` contains filtered ball position measurement
- NUsight graph `Ball ground truth error (x, y)` whenever ground truth arrives
