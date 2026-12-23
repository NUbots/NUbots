# SimK1Walk

Runs the mujoco_playground K1 joystick walk policy (79-obs / 22-action ONNX) on the
robot side at 50 Hz and emits the resulting arm and leg position targets as a
`message::actuation::Limbs` task.

It is the walk used by the `nusim/*` roles: NUSim ignores the firmware `Move()` RPC that
`skill::Walk` drives, so in sim locomotion inference lives in the NUbots stack and the
simulator only tracks servo joint commands. The robot roles use `skill::Walk`.

## Consumes

- `message::skill::Walk` (Director task) with the target velocity
- `message::platform::RawSensors` for joint feedback, gyro and the IMU attitude
- `message::booster::K1Mode` to log the robot's motion mode with every observation.

## Emits

- `message::actuation::Limbs` Task requesting the arms and legs are moved, containing arm and leg servo commands.
- `message::booster::BoosterMode` (CUSTOM) when the walk task starts
- `message::behaviour::state::WalkState`

## Contract

The observation/action layout is pinned in NUSim `docs/OBS_ACTION_CONTRACT.md`.

Two things are instrumented for hardware bring-up:

- At `log_level: TRACE` every tick emits `WALKOBS <tick> mode=<K1Mode> t=<s> dt=<s>` plus
  all 79 observations.
- Commanded joint positions are clamped to `joint_lower`/`joint_upper` (the trained model's
  ranges) and any clamp is logged at WARN
