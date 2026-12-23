# Formation

## Description

Stands the robot in its slot of the team's formation. Used for set pieces, for a kick-off until it is taken, and as the fallback in open play when `purpose::FieldPlayer` has `support_in_open_play` off.

The slots are in `Formation.yaml`, one for each player number in each mode (with fewer players, or a goalie that isn't number 1, the front slots are filled first: `utility::strategy::formation_slot`): `normal_play`, `kickoff_us`, `kickoff_them`, `throw_in_us` and so on. The mode is picked from the game controller's set play and whose it is, or by the task for a kick-off that hasn't been taken yet. A mode without its own slots uses `normal_play`. A slot is a position plus how far it follows the ball, within limits. The kick-off slots don't follow it, as the ball goes back to the centre mark.

As the slots don't depend on what the other robots are doing, a team we are playing alongside knows where to expect us.

## Usage

Include this module and emit a `message::purpose::Formation` Director task. `purpose::FieldPlayer` also reads `Formation.yaml` to know which players have a slot at a kick-off.

## Consumes

- `message::purpose::Formation` a task telling the robot to take its place in the formation.
- `message::localisation::Ball` information on where the ball is, for slots to follow it.
- `message::localisation::Field` to perform calculations in field space for positioning.
- `message::input::GameState` for the phase and set play, which pick the mode, and the players in the game.
- `message::support::GlobalConfig` for the player number, which picks the slot.
- `message::support::FieldDescription` for positioning relative to field size.

## Emits

- `message::strategy::WalkToFieldPosition` to tell the robot where to walk to on the field.
- `message::strategy::LookAtBall` to keep looking at the ball.
- `message::purpose::FormationPosition` where the robot would stand in formation, whatever it is doing now, for NUsight.

## Dependencies

- Director
- `utility::math::euler::pos_rpy_to_transform` to change the position and orientation into a homogenous transformation matrix.
