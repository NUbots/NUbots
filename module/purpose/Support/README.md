# Support

## Description

This module runs a support field player. It stays aligned with the ball on the y-axis, and stays a quarter of the field length away from the ball on the y-axis on whichever side is closest to the robot. It is then ready to take over as the attacker if the attacker becomes inactive.

Positions come from the formations in `Formation.yaml`. With `pass_options.enabled` in `Support.yaml` (the `robocup` and
`nusim/robocup` roles), open play (PLAYING with no set play) uses pass options instead (`src/pass_options.hpp`): two
spots ahead of the ball towards the goal we attack and out to either side, at passing distance, and a safety behind the
ball while it is in our own half. The players without the ball (this robot and active teammates that are not attacking
or in goal) share the spots out by least total walking distance, in player id order, so every robot comes to the same
answer from the shared positions. Each robot then moves its own spot, within `pass_options.search_radius`, to where a
pass would do the most good, as the Middle Size League's heat maps do: the chance a pass from the ball gets there past
the opponents times the value of the ball there (`utility::strategy::evaluation`), plus room from the nearest
opponent, less crowding of the other spots and distance from the spot. The robot faces the ball.

At a kick-off, until the ball is in play (moved off the centre spot, or `kick_off.ball_free_time` after play
started), the robot keeps to our own half, and outside the centre circle at the other team's kick-off, as the HSL
rules require.

When the opponents will get to the ball `pass_options.cover_margin` sooner than we can, the players without it cover
instead of offering passes: between the ball and our goal, offset to either side of the line.

When a teammate announces it is about to pass to this robot (`Purpose.pass_target` from the team message), the robot
stops where it is and faces the ball, so the passer has a still target and it is plain who the pass is for.

## Usage

Include this module and emit a Support Director task to have the robot act as a support player. Intended to be used when teammates already occupy the attack and defend roles.

## Consumes

- `message::purpose::Support` a task telling the robot to be a supporting player.
- `message::localisation::Ball` information on where the ball is, to align with it.
- `message::localisation::Field` to perform calculations in field space for positioning.
- `message::input::Sensors` to get the position of the robot.
- `message::support::FieldDescription` for positioning relative to field width.
- `message::localisation::Robots` for teammates' positions and purposes, to share out the pass options, opponents'
  positions, to stand where a pass can reach, and passes announced to this robot.
- `message::input::GameState` for the phase and set play, which pick the formation mode.

## Emits

- `message::strategy::WalkToFieldPosition` to tell the robot where to walk to on the field.

## Dependencies

- Director
- `utility::math::euler::pos_rpy_to_transform` to change the position and orientation into a homogenous transformation matrix.
