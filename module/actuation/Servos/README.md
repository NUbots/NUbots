# Servos

## Description

Forwards servo commands from the Director to the Booster K1 via the Booster Robotics SDK. It provides the
`message::actuation::Servos` task and converts it into a `message::booster::BoosterLowCmd`.

## Usage

Install `module::actuation::Servos` in the powerplant, and have a module that talks to the robot's low-level
controller (e.g. the Booster IO module) consume `BoosterLowCmd`.

Other modules request servo movement by emitting a `message::actuation::Servos` task. The command it carries is
passed through unchanged, so any joint limiting or smoothing needs to happen before the task is emitted. The
Providers run at `Priority::HIGH` so commands reach the robot with minimal delay.

A skill that drives the servos should declare `Needs<Servos>`, so that it only runs while the Director gives it the
servos.

The robot only follows these commands in CUSTOM mode, and this module looks after that so that no skill has to. The task
has two Providers: one for `When` the mode is CUSTOM, and one `Causing` it, which the Director uses otherwise. The second
asks for CUSTOM mode every `mode_request_period`, and sends the commands as well, as a robot that enters CUSTOM mode with
none to follow goes limp.

## Consumes

- `message::actuation::Servos` as a Director task (via `Provide`)
- `message::booster::K1Mode`, the mode the robot is in

## Emits

- `message::booster::BoosterLowCmd`
- `message::booster::BoosterMode` asking for CUSTOM mode

## Dependencies

- The Director (`module/extension/Director`)
- A module that sends `BoosterLowCmd` to the robot
