# PlaybackStability

## Description

Re-derives `Stability` from replayed `Sensors` during NBS playback, since `Stability` is a protobuf enum and cannot be
recorded. FALLEN mirrors GetUpPlanner (torso tilt above `fallen_angle`); STANDING mirrors SimK1GetUp's completion
(upright, knees extended and gyroscope quiet for `upright_time`).

## Usage

Include it in a playback role that runs modules gated on `Stability`, such as `roles/srif/replay.role`.

## Consumes

- `message::input::Sensors`

## Emits

- `message::behaviour::state::Stability`

## Dependencies
