# FieldPlayer

A general soccer field player - not the goalie.

## Description

In the `READY` mode, the player will dynamically position based on the number of team mates on each side. One robot (closest to the field center on the left side) will position either inside or just outside of the center circle for kick off.

The FieldPlayer will find the ball if it can't see it, and it will look at the ball if it can.

The robot that can have the ball soonest becomes the Attack player: the earliest time each robot, walking at
`estimated_walk_speed`, can be at the ball, a rolling one followed along its path as it slows (`ball_rolling_decel`).
With dribbling and receiving the ball is ours once we are at it, from whichever side, so there is no walking round it to
line up a kick. The robot that has the ball keeps it unless another can have it `ownership_switch_margin` sooner.
Only one robot plays the ball: a teammate that says over the team message it is dribbling or kicking (`Purpose.has_ball`)
and is at least as near the ball keeps it, and this robot doesn't challenge for it. A robot that is playing the
ball with `strategy::PlayBall` (the ball at its feet, a pass rolling in, or a kick under way) stays the attacker until it
is done, and a teammate attacker with the ball at their feet is left to it. A robot a teammate has announced a pass to
(`Purpose.pass_target`, within `pass_expect_time`) becomes an attacker straight away, so `strategy::PlayBall` gets it
ready to receive.

The closest robot to our own goal that isn't an Attack player will Defend. Any other player takes their place in the Formation.

If it's the other team's kick off and the kick off time isn't up and ball hasn't moved enough yet, the robot will wait.

In penalty positioning, the player will ReadyAttack. This will position the robot either offensively or defensively, ready for when play resumes.

## Usage

Use this module by including it in the role and emitting a `message::purpose::FieldPlayer` message to run the robot as a dynamic field player.

## Consumes

- `message::purpose::FieldPlayer` a task telling the robot to be a field player.
- `message::localisation::Ball` for determining who is closest to the ball, to become the Attack player.
- `message::localisation::Robots` to determine where team mates are and who has possession of the ball.
- `message::input::Sensors` to include ourselves in the list of robots.
- `message::localisation::Field` to calculate in field space.
- `message::input::GameState` for penalty and kick off information.
- `message::input::GameState::Phase` to know if it is the `READY` phase, or `PLAYING`, or another phase of the game.
- `message::support::GlobalConfig` to get our own player ID.
- `message::support::FieldDescription` to calculate ready positioning.
- `message::strategy::PlayBallState` (optional) to keep attacking while playing the ball.

## Emits

- `message::strategy::FindBall` tells the robot to find the ball if it hasn't seen it in a while.
- `message::strategy::LookAtBall` tells the robot to look at the ball if it does know where it is.
- `message::strategy::Attack` tells the robot to act as the attacking player.
- `message::strategy::ReadyAttack` tells the robot to get ready to attack, but something is preventing it from actually attacking (penalty positioning, kick off).
- `message::strategy::Defend` tells the robot to hang back near the goals to defend.
- `message::purpose::Formation` tells the robot it's not the attacking or defending player, it should instead take its place in the formation.
- `message::strategy::WalkToFieldPosition` task to walk to the calculated ready position.

## Dependencies

- Director
- `utility/strategy/positioning.hpp`
- `utility/strategy/soccer_strategy.hpp`
