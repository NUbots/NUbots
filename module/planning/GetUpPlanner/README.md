# GetUpPlanner

## Description

The GetUpPlanner module is used to automatically trigger a get up when the robot has fallen over.
It monitors the angle of the robot with the world z axis to see when it falls past a set threshold angle (the "fallen_angle"), and then triggers a getup action.

The planner waits for a quiet, tilted IMU for `settle_time_ms` (120 ms by default) so Walk can finish bracing.
It sets `GetUp.face_down` from the direction of gravity when it requests recovery. A zero interval triggers
recovery as soon as the tilt crosses `fallen_angle`.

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
