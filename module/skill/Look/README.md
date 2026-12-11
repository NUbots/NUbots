# Look

## Description

Converts head look-at commands into head rotation commands for the Booster Robotics SDK, to move the K1's
head using its built-in head control.

A smooth `message::skill::Look` task starts from measured head angles when available. The controller filters
the requested yaw and pitch in elapsed time and limits their combined angular speed. This applies to any smooth
direction request, including balls, goals and field landmarks. Direct commands still take effect immediately,
subject to the SDK head limits.

## Usage

Include this module to allow the robot to look in a given direction on the K1. Use in place of
`skill::Look`, which instead drives the head via the NUbots servo/kinematics stack.

## Consumes

- `message::skill::Look` A Task requesting to look in a direction, containing the vector `rPCt` (camera to
  target, in torso space) and a `smooth` flag.

## Emits

- `message::booster::BoosterHeadRot` containing the desired head yaw/pitch rotation, consumed by the
  Booster HardwareIO.

## Dependencies

- Director
- Eigen
