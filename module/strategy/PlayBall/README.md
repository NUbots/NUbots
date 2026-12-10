# PlayBall

## Description

Plays the ball with the mjlab K1 policies that `skill::Walk` runs: walks to the ball, receives it, dribbles it towards
the goal, passes it to an open teammate further up the field and shoots when in range. It is a small state machine
(`src/play_ball.hpp`, free of NUClear and unit tested) that runs at 25 Hz and, each step, asks for exactly one of the
walk and the ball skills, so only one policy steps at a time:

| Phase      | Runs                                    | Leaves for                                                                       |
| ---------- | --------------------------------------- | -------------------------------------------------------------------------------- |
| `APPROACH` | the walk, to just behind the ball       | `RECEIVE` when the ball is close, in front and nearly still, or a pass rolls in  |
| `RECEIVE`  | the receive policy (traps and holds)    | `DRIBBLE` once the ball has settled at the feet; `APPROACH` if it got away       |
| `DRIBBLE`  | the dribble policy, towards the goal    | `KICK` for a shot or a pass; `APPROACH` if the ball is lost                      |
| `KICK`     | the kick policy, at a fixed ball velocity | `APPROACH` after the kick lockout, while the policy finishes the swing and stands |

These are the hand-overs the policies were trained on (walk → receive, receive → dribble, dribble → kick), except kick →
walk, which is the only way back to the ball.

- **Shooting**: with the ball within `shoot.range` of the goal and the goal within `shoot.max_angle` of the heading, the
  ball is kicked at `shoot.speed`, aimed `goal_aim_inset` inside the nearer post.
- **Passing**: after `pass.min_possession` seconds of dribbling, the ball is passed to the teammate furthest up the field
  that is within reach and angle, with a clear lane, and at least `pass.min_progress` metres nearer the goal than the
  ball. After `pass.max_dribble_time` any open teammate will do. The pass is kicked to arrive at `pass.arrival_speed`
  against the ball's rolling deceleration.
- **Receiving**: a ball rolling at the robot (closing, passing within `incoming.radius`) is received standing; the
  receive policy moves to it. `purpose::FieldPlayer` ranks the attacker by where a rolling ball will come to rest, so the
  robot a pass is played to becomes the attacker and runs this.

Everything is in the field frame {f}, where the goal we attack is at -x.

## Usage

Include `skill::Walk` and this module in the role, and emit a `message::strategy::PlayBall` task. `purpose::Attack` does
when `ball_skills` is on in `Attack.yaml` (the `robocup` and `nusim/robocup` roles).

## Consumes

- `message::strategy::PlayBall` task
- `message::input::Sensors` for the robot's pose in the world
- `message::localisation::Field` for the field
- `message::localisation::Ball` for the ball's position and velocity
- `message::localisation::Robots` for teammates to pass to (active, by player id) and robots to keep the lanes clear of
- `message::support::FieldDescription` for the goal
- `message::support::GlobalConfig` for this robot's player id
- `message::behaviour::state::Stability`, starting again from `APPROACH` after a fall

## Emits

- `message::strategy::WalkToFieldPosition` task in `APPROACH`
- `message::skill::BallSkill` task (receive, dribble, kick) in the other phases
- `message::strategy::PlayBallState` every step: the phase, and whether the robot is committed (has the ball, is
  receiving a pass or is kicking), which `purpose::FieldPlayer` uses to keep it the attacker until it is done

## Dependencies

- Director
- `skill::Walk` with its ball-skill policies
