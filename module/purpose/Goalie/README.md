# Goalie

## Description

Play soccer in the goalie position.

In the ready state, walks to the goals.

In the playing state, the goalie stands `distance_out` out from the middle of the goal towards the ball, where it covers more of the goal than on its line (`utility::strategy::evaluation::goalie_spot`), moves in front of a ball that is on its way in (`save_spot`), and with the ball in our third of the field it plays it if it is the closest player and no teammate says it has the ball. A ball it is playing is kept until it is `play_hysteresis` out of our third, so a ball on the edge doesn't start and stop its attack every step. The field players count the goalie when choosing who goes for the ball under the same rule (`utility::strategy::goalie_plays_ball`). It takes our goal kicks (`utility::strategy::goalie_takes_restart`), so that the field players are up the field to be passed to. It minds the goal at every other set play, ours or theirs.

While a teammate says it has the ball the goalie comes up as someone to pass back to (`come_up`): `behind` the ball on our goal's side, clear of opponents and no further than `furthest` from our goal (`utility::strategy::evaluation::goalie_up_spot`). A pass announced to it is its to play wherever that is. It goes back once nobody has said they have the ball for `hold` seconds, or a ball is on its way into the goal.

If there are no teammates, it will act as a normal FieldPlayer.

If the ball is not visible it will look around without moving.

## Usage

Add this module to the role and emit a Goalie Task.

## Consumes

- `message::strategy::Goalie` a Task requesting to play as a Goalie
- `message::input::GameState` to get information about the state of the game, including penalties
- `message::input::GameState::Phase` to get specific information about the current game phase (initial, ready, set, playing, etc).
- `message::localisation::Ball` for determining if the ball is in our half, and act appropriately.
- `message::localisation::Robots` to determine where team mates are, whether one has the ball and whether one is passing to us.
- `message::strategy::PlayBallState` (optional) to keep playing a ball it has.
- `message::input::Sensors` to include ourself in possession and distance calculations
- `message::localisation::Field` to calculate in field space.
- `message::support::GlobalConfig` to get our own player ID.
- `message::support::FieldDescription` to calculate where the goals are for positioning.

## Emits

- `message::strategy::StandStill` a Task requesting to stand still and not move, outside of `READY` or `PLAYING`
- `message::planning:::LookAround` a Task requesting to look around for the ball
- `message::strategy::LookAtBall` a Task requesting to look at a known ball
- `message::strategy::WalkToFieldPosition` Task requesting to walk to position on field, for positioning at the goals
- `message::strategy::Attack` tells the robot to act as the attacking player when the ball is close to the goals
- `message::purpose::FieldPlayer` a task telling the robot to be a field player, when there are no teammates.
- `message::purpose::Purpose` information on the position the robot is playing (goalie), its ID and active state.

## Dependencies

- Director
