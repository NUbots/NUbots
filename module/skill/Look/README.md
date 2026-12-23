# Look

## Description

Moves the head so that the robot is looking in a given direction, with the option for smoothing.

## Usage

Include this module to make the robot look in the given direction.

## Consumes

- `message::skill::Look` A Task requesting to look in a direction, containing the vector from the camera to the target and whether to smooth the movement.

## Emits

- `message::actuation::HeadIK` Task requesting the head is moved, containing the look direction and head servo gains.

## Dependencies
