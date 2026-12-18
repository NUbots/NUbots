# Look

## Description

Converts a torso-frame look direction into a Director `message::actuation::Head` subtask with yaw and pitch
servo positions. The head request inherits its calling behaviour's priority.

A smooth `message::skill::Look` task starts from measured head angles when available. The controller filters
the requested yaw and pitch in elapsed time and limits their combined angular speed. This applies to any smooth
direction request, including balls, goals and field landmarks. Direct commands still take effect immediately,
subject to the SDK head limits.

## Usage

Include `skill::Look` and `actuation::Servos` in the K1 role.

## Consumes

- `message::input::Sensors` for the measured head angles at the start of a task (optional).
- `message::skill::Look` A Task requesting to look in a direction, containing the vector `rPCt` (camera to
  target, in torso space) and a `smooth` flag.

## Emits

- `message::actuation::Head` with immediate `HEAD_YAW` and `HEAD_PITCH` servo positions.

## Dependencies

- Director
- Eigen
