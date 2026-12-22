# PlayBall

## Description

Plays the ball with the mjlab K1 policies that `skill::RLSkills` runs: walks to the ball, receives it, dribbles it towards
the goal, passes it to a teammate and shoots, choosing between them by what each is worth. It is a small state machine
(`src/play_ball.hpp`, free of NUClear and unit tested) that runs at 25 Hz and, each step, asks for exactly one of the
walk and the ball skills, so only one policy steps at a time:

| Phase      | Runs                                      | Leaves for                                                                        |
| ---------- | ----------------------------------------- | --------------------------------------------------------------------------------- |
| `APPROACH` | the walk, to just behind the ball         | `RECEIVE` when the ball is close, in front and nearly still, or a pass rolls in   |
| `RECEIVE`  | the receive policy (traps and holds)      | `DRIBBLE` once the ball has settled at the feet; `APPROACH` if it got away        |
| `DRIBBLE`  | the dribble policy, towards the goal      | `KICK` for a shot or a pass; `APPROACH` if the ball is lost                       |
| `KICK`     | the kick policy, at a fixed ball velocity | `APPROACH` after the kick lockout, while the policy finishes the swing and stands |

These are the hand-overs the policies were trained on (walk → receive, receive → dribble, dribble → kick), except kick →
walk, which is the only way back to the ball.

What to do with the ball is decided every step of the dribble by `utility::strategy::evaluation`
(`shared/utility/strategy/play_evaluation.hpp`), after the passing teams of the Middle and Small Size leagues. Each
option is worth its chance of working times what having the ball where it ends up is worth, less what losing it would
give the other team (`decide`):

- **Passing**: a pass's chance of arriving is how likely it is on target (the kick's measured direction error over the
  distance, against how far the receiver can reach, walking to meet it) times how likely it beats every opponent to
  every point of its path, by a margin of time (ball rolling out at `model.rolling_decel`, opponents walking at
  `model.opponent_speed` after a reaction time). It is kicked to arrive at `model.pass_arrival_speed`. A pass is played
  when it is worth `decide.pass_gain` more than the best dribble.
- **Aiming and the handshake**: before passing, the robot turns with the ball to face the receiver (`aim`), so the
  pass is accurate and it is plain who it is for. The receiver is told over the team message
  (`PlayBallState.pass_target`, sent by `network::RobotCommunication`). It turns on the spot to face the ball and waits
  in the receive policy (`receive_pass`), answering over the team message that it is ready
  (`PlayBallState.ready_for`). The passer kicks once its receiver is ready, or after `aim.ready_timeout`.
- **Shooting**: the aim in the goal mouth with the most room from blockers, scored by how much of the goal the kick's
  accuracy can hit, falling off beyond `model.free_shot_distance`, times the part of the goal no opponent can block in
  time; the opponent nearest the goal is judged as a keeper, with more reach (`model.keeper_*`). Within
  `decide.shoot_distance` of the goal (about the penalty area) any shot worth `decide.shot_min` is taken; further out,
  one worth `decide.shot_take` is, or the best of the options if it is the shot.
- **Dribbling**: a fan of directions about the goal's (`dribble`), each scored `dribble.horizon` ahead by the chance no
  opponent gets to the ball first and the value of the place it leads to (counting the shot the keeper leaves open).
  Faster with nobody near.
- **Restarts**: our kick-off, throw-in, corner, goal kick and free kick are one scripted kick (`restart`), following
  the HSL rules. From a kick-off or indirect restart the ball is passed straight away: the nearest teammate at least
  `restart.min_distance` away is told of the pass from the start, and the kicker walks up behind the ball lined up on
  it and kicks from the walk once the receiver says it is ready (or after `aim.ready_timeout`). Failing that (or from
  a direct restart) the ball is held (at most `restart.max_wait`, inside the 5 s ball-holding limit) until a teammate
  is at least `restart.min_distance` away, then passed to the nearest one, aimed as any pass is. A goal cannot be scored
  directly from a kick-off or throw-in; from a corner, goal kick or direct free kick a shot worth `decide.shot_take`
  is taken instead. The kicker may not touch the ball again until another player has, so it keeps off it until
  another robot has been within `restart.other_touch_distance` of it. A direct restart is over once the ball leaves its spot
  (`restart.ball_radius`); a kick-off or indirect one lasts until the ball is kicked, another robot touches it, or it
  is dribbled `restart.dribble_radius` away, so the taker can turn with the ball to aim its pass.
- **One robot on the ball**: a robot dribbling or kicking says so over the team message (`PlayBallState.has_ball`).
  A teammate at least as near the ball that says it has it is left to it: this robot stands off, watching, and gives
  the ball up if it was dribbling too.
- **Receiving**: a ball rolling at the robot (closing, passing within `incoming.radius`) is received standing; one that
  would pass further away, within `incoming.intercept_reach`, is walked to. `purpose::FieldPlayer` ranks the attacker
  by where a rolling ball will come to rest, so the robot a pass is played to becomes the attacker and runs this.

Everything is in the field frame {f}, where the goal we attack is at -x.

### Inspired by

The scoring isn't an implementation of any one paper, but is inspired by:

- [Stone and McAllester, _An Architecture for Action Selection in Robotic Soccer_ (2001)](https://www.cs.utexas.edu/~pstone/Papers/bib2html-links/AA01-keepaway.pdf): the further ahead of the opponents a teammate gets to a pass, the more likely it is to work, and each option is scored by its chance of working and what it is worth if it does.
- [Biswas et al., _CMDragons 2014 Extended Team Description_](https://ssl.robocup.org/wp-content/uploads/2019/01/2014_ETDP_CMDragons.pdf), section 3: choosing where to receive a pass by the chance it arrives times the chance of scoring from there, including whether an opponent can cut it off, how accurate it is and how open the goal is.
- [Neves et al., _A New Approach for Dynamic Strategic Positioning in RoboCup Middle-Size League_ (2015)](https://doi.org/10.1007/978-3-319-23485-4_43): utility maps for finding the best place to receive a pass.

## Usage

Include `skill::RLSkills` and this module in the role, and emit a `message::strategy::PlayBall` task. `purpose::Attack` does
when `ball_skills` is on in `Attack.yaml` (the `robocup` and `nusim/robocup` roles).

## Consumes

- `message::strategy::PlayBall` task
- `message::input::Sensors` for the robot's pose in the world
- `message::localisation::Field` for the field
- `message::localisation::Ball` for the ball's position and velocity
- `message::localisation::Robots` for teammates to pass to (active, by player id) and robots to keep the lanes clear of
- `message::support::FieldDescription` for the goal
- `message::support::GlobalConfig` for this robot's player id
- `message::input::GameState` for our kick-off
- `message::behaviour::state::Stability`, starting again from `APPROACH` after a fall

## Emits

- `message::strategy::WalkToFieldPosition` task in `APPROACH`
- `message::skill::BallSkill` task (receive, dribble, kick) in the other phases
- `message::strategy::PlayBallState` every step: the phase, whether the robot is committed (has the ball, is
  receiving a pass or is kicking), which `purpose::FieldPlayer` uses to keep it the attacker until it is done, and the
  teammate it is aiming a pass at, which `network::RobotCommunication` tells the team

## Dependencies

- Director
- `skill::RLSkills` with its ball-skill policies
