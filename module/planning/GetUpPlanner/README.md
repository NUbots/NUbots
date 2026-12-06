# GetUpPlanner

## Description

The GetUpPlanner module is used to automatically trigger a get up when the robot has fallen over.
It runs while `message::behaviour::state::Stability` is `FALLEN` and triggers a getup action. When the getup is done it emits `Stability::STANDING`.

## Usage

Emit a `message::planning::GetUpWhenFallen` as a Task.

## Consumes

- `message::behaviour::state::Stability` to know when the robot has fallen
- `message::planning::GetUpWhenFallen` as a Task to activate this module to watch for when to run a getup

## Emits

- `message::skill::GetUp` as a task to trigger a get up action when appropriate
- `message::behaviour::state::Stability` as `STANDING` when the get up is done

## Dependencies

- Director
- A module that can provide GetUp
