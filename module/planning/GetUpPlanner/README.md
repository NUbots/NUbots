# GetUpPlanner

## Description

The GetUpPlanner module is used to automatically trigger a get up when the robot has fallen over.
It monitors the angle of the robot with the world z axis to see when it falls past a set threshold angle (the "fallen_angle"), and then triggers a getup action.

For a walk policy that braces during a fall, set `settle_time_ms` to a positive duration. The planner then waits for a continuously tilted, quiet IMU before requesting recovery and marks a settled forward fall with `GetUp.face_down`. A value of zero uses the usual angle threshold immediately.

## Usage

Emit a `message::plan::GetUpWhenFallen` as a Task.
Make sure that it has higher challenge priority than other recovery related tasks such as falling relax!
If relax has higher priority it may trigger mid getup

## Consumes

- `message::input::Sensors` to determine when the robot is in an appropriate state to get up
- `message::plan::GetUpWhenFallen` as a Task to activate this module to watch for when to run a getup

## Emits

- `message::skill::GetUp` as a task to trigger a get up action when appropriate

## Dependencies

- Director
- A module that can provide GetUp
