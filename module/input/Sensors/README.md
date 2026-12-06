# Sensors

## Description

Emits a `message::input::Sensors` message based on input from the K1's odometry and sensor data.

## Usage

When installed, it subscribes to the head pose DDS topic at startup and reacts to incoming
`message::platform::RawSensors` to build and emit a
`message::input::Sensors` each tick along with the odometry from the K1. Button edge transitions are also detected and emitted as separate messages.

It also works out the robot's `message::behaviour::state::Stability`, emitted only when it changes:

- `FALLEN` when the angle between the torso z axis and the world z axis is greater than `fallen_angle`. Once fallen,
  the stability is held at `FALLEN` until a different `Stability` is emitted elsewhere (eg. when a get up is done),
  so a get up is not interrupted as the robot passes back under `fallen_angle`.
- `FALLING` when two of the three smoothed signals (gyroscope magnitude, accelerometer magnitude, accelerometer
  angle) are past their `falling` threshold, or the accelerometer angle is on its own.
- `STANDING` when the walk is stopped or there is no `WalkState` yet, and `DYNAMIC` while walking.

The head pose reader is also created once at startup; changing `head_pose.topic` in config after that requires a
restart to take effect.

## Consumes

- `message::platform::RawSensors` to build the outgoing `Sensors` message, including servo, IMU, button, and LED
  state.
- `message::booster::BoosterOdometry`, paired with `RawSensors`, for the robot's odometry-derived world pose.
- `message::booster::BoosterOdometryTwist` (optional) for `vTw`, the body-frame twist rotated into the world by
  `Htw`. Without a twist newer than `odometry_twist_max_age`, `vTw` is NaN.
- `message::booster::BoosterModeState` to detect motion mode changes and reset the odometry zero offset.
- `message::localisation::ResetFieldLocalisation` to reset the odometry zero offset after a localisation reset.
- `message::behaviour::state::Stability` (optional), the current stability, so it is only emitted when it changes
  and the `FALLEN` hold can be ended by another module.
- `message::behaviour::state::WalkState` (optional) to tell standing from walking.

## Emits

- `message::input::Sensors` with filtered/converted sensor data and odometry.
- `message::behaviour::state::Stability` when the robot's stability changes.
- `message::input::ButtonLeftDown` / `ButtonLeftUp` when the left button changes state.
- `message::input::ButtonMiddleDown` / `ButtonMiddleUp` when the middle button changes state.

## Dependencies

- Eigen
- Booster Robotics SDK
