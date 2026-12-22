# Servos

## Description

Forwards servo commands from the Director to the Booster K1 via the Booster Robotics SDK. It provides the
`message::actuation::Servos` task and converts it into a `message::booster::BoosterLowCmd`.

## Usage

Install `module::actuation::Servos` in the powerplant, and have a module that talks to the robot's low-level
controller (e.g. the Booster IO module) consume `BoosterLowCmd`.

Other modules request servo movement by emitting a `message::actuation::Servos` task. The command it carries is
passed through unchanged, so any joint limiting or smoothing needs to happen before the task is emitted. The
`Provide` runs at `Priority::HIGH` so commands reach the robot with minimal delay.

Look submits yaw and pitch as a Director `message::actuation::Head` task. Servos forwards the
winning servo map as a regular `Head` message. An empty map releases the head on task stop.

## Consumes

- `message::actuation::Servos` and `message::actuation::Head` as Director tasks

## Emits

- `message::booster::BoosterLowCmd`
- `message::actuation::Head`

## Dependencies

- The Director (`module/extension/Director`)
- A module that sends `BoosterLowCmd` to the robot
