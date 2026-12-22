# FieldPlayer

A general soccer field player - not the goalie.

## Description

In the `READY` mode, the player will dynamically position based on the number of team mates on each side. One robot (closest to the field center on the left side) will position either inside or just outside of the center circle for kick off.

The FieldPlayer will find the ball if it can't see it, and it will look at the ball if it can.

In open play it picks one of these, worked out in `src/roles.hpp`:

- **Attack**: go for the ball. One robot at a time.
- **Defend**: stay between the ball and our goal. The robot closest to our own goal, leaving out the attacker and the goalie.
- **Support**: everyone else. Offer a pass up the field while we have the ball, and block passes while the opponents do. With `support_in_open_play` off they hold the `normal_play` **Formation** instead.

With only one robot left besides the attacker and the goalie (3v3), it defends when the opponents have the ball or it is in our third of the field, and supports otherwise.

The opponents have the ball when they can be at it `opponents_first_margin` sooner than we can.

At our set pieces the attacker takes it (the goalie a goal kick) and everyone else **supports**, offering a pass. At theirs the robot closest to our own goal defends, and everyone else takes their place in the **Formation**. At a kick-off everyone but the kicker holds the kick-off formation until it is taken.

Who attacks depends on `attack_by_ownership`:

- Off: the robot that can line up a kick behind the ball soonest.
- On, for `strategy::PlayBall`: the robot that can have the ball soonest, a rolling one followed along its path, from whichever side it comes. The robot that has the ball keeps it unless another can have it `ownership_switch_margin` sooner, a robot in the middle of playing it stays the attacker until it is done, and a teammate that says it has the ball (`Purpose.has_ball`) and is at least as near is left to it. A robot a teammate has announced a pass to (`Purpose.pass_target`, within `pass_expect_time`) becomes an attacker straight away, to get ready to receive it. Once the ball is rolling to it, it stays that robot's for up to `pass_follow_time`, and the passer supports rather than chasing its own pass.

If it's the other team's kick off and the kick off time isn't up and ball hasn't moved enough yet, the robot will wait.

While a penalty kick is set up, the field player nearest the mark goes behind the ball if the kick is ours. Everyone else waits outside the penalty area, behind the ball.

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
- `message::purpose::Support` tells the robot to help the attacker from a good position, and whether the opponents have the ball.
- `message::purpose::Formation` tells the robot to take its place in the formation, for a set piece or as the fallback.
- `message::strategy::WalkToFieldPosition` task to walk to the calculated ready position.

## Dependencies

- Director
- `utility/strategy/positioning.hpp`
- `utility/strategy/soccer_strategy.hpp`
