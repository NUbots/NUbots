# Servos

## Description

Takes specific servo requests and emits a ServoTarget for them. Uses Director DSL such that each servo can only be accessed by one Provider at a time.
Individual Servo Providers are Done when their finish time is reached.
Limb Providers are Done when all of the Servos in the Limb are Done.
Sequence Providers run a sequence of Limbs one after the other. They are done when the final Limb is Done.

## Usage

Emit a servo, limb or sequence task, with priority to run according to the Director algorithm.

## Consumes

- `message::actuation::HeadYaw` and the other servo messages in `message/actuation/Servos.proto`, each a Task requesting a single servo is moved, containing the servo command.
- `message::actuation::Head`, `message::actuation::Body` and the other limb messages in `message/actuation/Limbs.proto`, each a Task requesting a group of servos is moved, containing a servo command for each servo in the group.
- `message::actuation::HeadSequence`, `message::actuation::BodySequence` and the other sequence messages in `message/actuation/Limbs.proto`, each a Task requesting a sequence of limb movements is run, containing the servo commands for each frame.

## Emits

- `message::actuation::ServoTarget` containing the target position, gains, torque and time for a single servo.
- Servo Tasks from `message/actuation/Servos.proto` requesting each servo in a limb Task is moved.
- Limb Tasks from `message/actuation/Limbs.proto` requesting the servos in each frame of a sequence Task are moved, one frame after the other.
- `Done` when the servo, limb or sequence Task is Done.

## Dependencies

- `utility/actuation/ServoMap.hpp` to map each servo message to its servo ID
