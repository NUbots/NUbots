# Servos

## Description

Forwards servo commands from the Director to the Booster K1 via the Booster Robotics SDK. It provides the
`message::actuation::Servos` task and converts it into a `message::booster::BoosterLowCmd`.

## Usage

Install `module::actuation::Servos` in the powerplant, and have a module that talks to the robot's low-level
controller (e.g. the Booster IO module) consume `BoosterLowCmd`.

Body skills emit a `message::actuation::Servos` task. Whole-body commands pass through directly.
Look requests the existing `message::actuation::Head` resource with a yaw/pitch pair in ServoID order.
The Director selects the active head task. The actuator sends its target to firmware walking modes via
`BoosterHeadRot`. In CUSTOM, a serial body command with `head_from_task` gets the selected head target
in SDK slots 0 and 1 using the `look_head` gains. Releasing Head clears that target. With no owner, the
actuator uses measured head angles if available.

`HeadLimits.yaml` defines the K1 yaw and pitch bounds and the serial pitch ceiling in radians.
Servos publishes `message::actuation::HeadLimits` when this configuration loads or changes.
Look, HardwareIO and SimK1Walk use these same limits.

## Consumes

- `message::actuation::Servos` and `message::actuation::Head` as Director tasks
- `message::input::Sensors` for measured head angles

## Emits

- `message::booster::BoosterLowCmd`
- `message::booster::BoosterHeadRot`

## Dependencies

- The Director (`module/extension/Director`)
- A module that sends `BoosterLowCmd` to the robot
