# Support

## Description

Helps the attacker in open play, by always being somewhere useful:

- While we have the ball, it offers a pass. It stands ahead of the ball, up the field and out to one side, then moves up to `search_radius` to where a pass would do the most good: likely to arrive past the opponents, somewhere worth having the ball, with room to receive it. This is also a good place to attack from. A place also counts for what a through ball from the ball to this robot there would be worth (`through_weight`), so it stands where it can run on to one, and it keeps `opponent_clearance` from opponents.
- While the opponents have the ball, it blocks a pass. It stands in the way of a pass to the opponent it would hurt the most to let have the ball. With nobody to block, it gets between the ball and our goal, off to one side of the defender.

The robot always faces the ball, ready to receive it.

With more than one supporter, each works out the same spots and shares them out by least walking distance, in player id order, so they spread out without talking about it. It also keeps clear of where teammates actually are, as robots from a team we are playing alongside may not run this code.

The positions are worked out in `src/positions.hpp`, using `utility::strategy::evaluation`. Set pieces and kick-offs are played from `purpose::Formation`, and staying back to protect our goal is `purpose::Defend`.

## Usage

Include this module and emit a `message::purpose::Support` Director task, saying whether the opponents have the ball. `purpose::FieldPlayer` does this when `support_in_open_play` is on.

## Consumes

- `message::purpose::Support` a task telling the robot to be a supporting player.
- `message::localisation::Ball` for where the ball is.
- `message::localisation::Field` to calculate in field space.
- `message::localisation::Robots` (optional) for where teammates and opponents are.
- `message::input::Sensors` for where this robot is.
- `message::input::GameState` to know which teammate is the goalie.
- `message::support::GlobalConfig` for our own player ID.
- `message::support::FieldDescription` for the size of the field.

## Emits

- `message::strategy::WalkToFieldPosition` to tell the robot where to walk to on the field.
- `message::strategy::LookAtBall` to keep looking at the ball.
- `message::purpose::SupportPosition` where the robot is going, for NUsight.

## Dependencies

- Director
- `utility::strategy::evaluation` to score passes.
- `utility::math::euler::pos_rpy_to_transform` to change the position and orientation into a homogenous transformation matrix.
