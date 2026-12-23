# Servos

## Description

Takes specific servo requests and emits a ServoTarget for them. Uses Director DSL such that each servo can only be accessed by one Provider at a time.
Limb Providers emit a Task for each Servo in the Limb.

## Usage

Emit a servo or limb task, with priority to run according to the Director algorithm.

## Consumes

- `message::actuation::HeadYaw` and the other servo messages in `message/actuation/Servos.proto`, each a Task requesting a single servo is moved, containing the servo command.
- `message::actuation::Head`, `message::actuation::Body` and the other limb messages in `message/actuation/Limbs.proto`, each a Task requesting a group of servos is moved, containing a servo command for each servo in the group.

## Emits

- `message::actuation::ServoTarget` containing the target position, gains, torque and time for a single servo.
- Servo Tasks from `message/actuation/Servos.proto` requesting each servo in a limb Task is moved.

## Dependencies

- `utility/actuation/ServoMap.hpp` to map each servo message to its servo ID
