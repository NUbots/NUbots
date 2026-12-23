# Kinematics

## Description

Provides inverse kinematics for the head. The head is moved with servo commands when the robot is in CUSTOM mode, and with the Booster SDK head rotation command in any other mode. Will emit a Done Task when the head is Done.

## Usage

Emit a `message::actuation::HeadIK` message as a task.

## Consumes

- `message::actuation::HeadIK` A Task requesting the head is moved using Inverse Kinematics, containing the vector that the head should look along and the servo gains, torque and time to reach the position.
- `message::booster::K1Mode` to determine how the head should be moved.

## Emits

- `message::actuation::Head` Task requesting the head is moved, containing head servo commands, when in CUSTOM mode.
- `message::booster::BoosterHeadRot` to rotate the head using the Booster SDK, when not in CUSTOM mode.
- `Done` when the Head Task is Done.

## Dependencies

- The coordinates utility
