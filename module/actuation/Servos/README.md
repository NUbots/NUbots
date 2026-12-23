# Servos

The Director selects which task controls a limb. Servos publishes the winning targets for the platform
module to apply.

## Limb tasks

Use a `Head`, `LeftArm`, `RightArm`, `LeftLeg` or `RightLeg` task from `message::actuation`. Each task
contains a map from `ServoID` to `ServoCommand`. A task can specify just one joint, but owns the limb
as a unit. For example, Look requests head yaw and pitch together.

The same templated provider handles each limb. It publishes the corresponding limb message with only
that limb's targets. On release it publishes an empty map so the platform can discard cached targets.

## Groups and sequences

`Arms`, `Legs`, `Limbs`, `UpperBody` and `Body` request their constituent limbs through the Director.
The provider sends a subtask for each limb with targets. `Limbs` includes both arms and both legs.
`Body` also includes the head.

Each task has a matching sequence type, such as `HeadSequence`. A frame with timed commands
(`DoneType::TIME`) finishes at the last requested joint deadline across its active limbs. An untimed
command (`DoneType::NONE`) holds the frame until the requester replaces or releases it.

## Booster K1

HardwareIO consumes the `Head` map. Arm and leg maps require a platform consumer before they can
drive hardware. Walk, kick and get-up use a separate whole-body `message::actuation::Servos` task.
Servos forwards its `BoosterLowCmd` unchanged. HardwareIO applies head targets only when the command
delegates head control.
