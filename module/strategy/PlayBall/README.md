# PlayBall

## Description

Plays the ball with the mjlab K1 policies that `skill::RLSkills` runs: walks to the ball, receives it, dribbles it towards
the goal, passes it to a teammate and shoots, choosing between them by what each is worth. It is a small state machine
(`src/play_ball.hpp`, free of NUClear and unit tested) that runs at 25 Hz and, each step, asks for exactly one of the
walk and the ball skills, so only one policy steps at a time:

| Phase      | Runs                                                                | Leaves for                                                                                                                            |
| ---------- | ------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------- |
| `APPROACH` | the walk, to just behind the ball                                   | `DRIBBLE` when the ball is close, in front and slow; `RECEIVE` when a pass rolls in                                                   |
| `RECEIVE`  | the receive policy (traps and holds), or the first-time pass policy | `DRIBBLE` once the ball has settled at the feet; `APPROACH` if it got away or was played on                                           |
| `DRIBBLE`  | the dribble policy, towards the goal                                | `KICK` for a shot or a pass; `APPROACH` if the ball is lost                                                                           |
| `KICK`     | the kick policy, at a fixed ball velocity                           | `APPROACH` after the kick lockout (`kick.timeout` can let it wait for the ball to go), while the policy finishes the swing and stands |

A skill is only asked for in the states its policy was trained on, with the limits in `PlayBall.yaml`:

- **Receive** (from the walk or standing): a ball rolling in from within 7 m, passing within 0.35 m, the robot facing it.
  A pass that isn't is walked or turned to first.
- **Dribble** (from the walk or receive): a still or slow ball just ahead, so a loose ball is dribbled away without
  stopping.
- **Kick**, from a dribble: the ball at the feet, rolling no faster than `kick.max_ball_speed`, within 135° of the heading
  (45° for the hardest). From standing: the ball within `kick.stand_cone` of the heading. Not from the walk, so a restart
  is kicked after standing at the ball for `kick.stand_time`.

Kick → walk is the exception: it was not trained, but is the only way back to the ball. A pass arriving faster than the
3.5 m/s the receive policy was trained to is still received, as nothing else could play it.

What to do with the ball is decided every step of the dribble by `utility::strategy::evaluation`
(`shared/utility/strategy/play_evaluation.hpp`), after the passing teams of the Middle and Small Size leagues. Each
option is worth its chance of working times what having the ball where it ends up is worth, less what losing it would
give the other team (`decide`):

- **Passing**: a pass's chance of arriving is how likely it is on target (the kick's measured direction error over the
  distance, against how far the receiver can reach, walking to meet it) times how likely it beats every opponent to
  every point of its path, by a margin of time (ball rolling out at `model.rolling_decel`, opponents walking at
  `model.opponent_speed` after a reaction time). It is kicked to arrive at `model.pass_arrival_speed`. A pass is played
  when it is worth `decide.pass_gain` more than the best dribble and has `decide.pass_min_probability` of arriving.
  A kicked ball slides before it rolls, and goes on as if kicked at `model.kick_roll` of its speed. No ball is played past
  an opponent nearer its line than `through.lane_clearance`, plus `through.lane_spread` for each metre it has rolled.
- **Through balls** (`through`): a ball can also be played ahead of a teammate, to stop where they get to it first. Kicks
  over a `fan` of directions and speeds are tried, and each is a race: when the teammate, running at `run_speed` from
  `run_reaction` after the kick, first gets to the rolling ball, against when any opponent does. One is played when it has
  `min_probability` of working, is worth `gain` more than a pass to feet, and no opponent is within `space` of the ball.
  The teammate is told where it will stop (`PlayBallState.through_ball` and `pass_spot`) and starts running there. It is
  never played to our goalie.
- **Striking from the walk** (`strike`): a still ball ahead of a walking robot is kicked without dribbling it first, which
  is quicker than an opponent can close it down. The limits (`near`, `far`, `cone`, `max_ball_speed`, `max_angle`) are
  where the kick policy was measured to be accurate from a walk.
- **Aiming and the handshake**: before passing, the robot turns with the ball to face the receiver (`aim`), so the
  pass is accurate and it is plain who it is for. The receiver is told over the team message
  (`PlayBallState.pass_target`, sent by `network::RobotCommunication`). It turns on the spot to face the ball and waits
  in the receive policy (`receive_pass`), answering over the team message that it is ready
  (`PlayBallState.ready_for`). The passer kicks once its receiver is ready, or after `aim.pass_ready_timeout`
  (`aim.ready_timeout` at our restarts), or straight away with an opponent on it.
- **Shooting**: the aim in the goal mouth with the most room from blockers, scored by how much of the goal the kick's
  accuracy can hit, falling off beyond `model.free_shot_distance`, times the part of the goal no opponent can block in
  time; the opponent nearest the goal is judged as a keeper, with more reach (`model.keeper_*`). Within
  `decide.shoot_distance` of the goal (about the penalty area) any shot worth `decide.shot_min` is taken; further out,
  only one worth `decide.shot_take`, so otherwise the ball is dribbled closer. The robot takes its time: the ball must
  have been at its feet for `decide.min_possession`, and it turns with the ball to face the shot before it kicks
  (`aim.shot_*`). With an opponent within `decide.pressure_distance` of the ball it shoots as soon as it faces the
  shot, from further out too if that is worth more than the best dribble.
- **Dribbling**: a fan of directions about the goal's (`dribble`), each scored `dribble.horizon` ahead by the chance no
  opponent gets to the ball first and the value of the place it leads to (counting the shot the keeper leaves open).
  Faster with nobody near. It is careful of opponents, which count as able to take the ball from
  `model.dribble_clearance` away, so it turns away from them early, and passes before it is closed down. A direction the
  robot has to turn to counts the time that takes (`turn_time`), in which opponents close in, and one that leads within
  `contact_distance` of a robot costs up to `contact_cost`.
- **First-time passes and shots** (`first_time`): a pass rolling in can be played on to a teammate, or at the goal,
  without trapping it. It is less reliable than trapping the ball and kicking it, so it is only chosen when an opponent
  would close the robot down before that, or it is otherwise worth clearly more, and it is likely enough to work. The
  options are compared by the measured chances in the config. The policy can only send the ball within 90° of where the
  pass came from. Chosen, it is kept to, and the teammate it goes to is told as for any pass.
- **Penalties**: ours is one kick at the goal from standing, lined up on the corner with the most room from the keeper.
- **Restarts**: our kick-off, throw-in, corner, goal kick and free kick are one scripted kick (`restart`), following
  the HSL rules. From a kick-off or indirect restart the ball is passed straight away: the kicker
  walks up behind the ball lined up on the teammate at least `restart.min_distance` away that it is likeliest to reach,
  tells it of the pass once within `restart.announce_distance` of the ball, stands, and kicks once the receiver says it
  is ready (or after `aim.ready_timeout`). After `restart.max_wait` more it steps in closer and
  kicks from as far off its line as the policy can, rather than wait to be lined up exactly. Failing that (or from
  a direct restart) the ball is held (at most `restart.max_wait`, inside the 5 s ball-holding limit) until a teammate
  is at least `restart.min_distance` away, then passed to the nearest one, aimed as any pass is. A goal cannot be scored
  directly from a kick-off or throw-in; from a corner, goal kick or direct free kick a shot worth `decide.shot_take`
  is taken instead. The kicker may not touch the ball again until another player has, so it keeps off it until
  another robot has been within `restart.other_touch_distance` of it. A direct restart is over once the ball leaves its spot
  (`restart.ball_radius`); a kick-off or indirect one lasts until the ball is kicked, another robot touches it, or it
  is dribbled `restart.dribble_radius` away, so the taker can turn with the ball to aim its pass. The taker never
  walks through the ball: it goes round it, `restart.clearance` clear, and may kick up to `restart.max_angle` off its
  heading so it has less far to go.
- **Our own goal**: no pass is played which, kicked up to `decide.own_goal_spread` off and missed by its receiver, could
  roll into our goal. That was how most goals against us went in. It holds for passes, first-time passes and restarts.
- **Clearing**: with the ball within `decide.clear_distance` of our goal and an opponent within `decide.clear_pressure` of
  it, the robot kicks it clear, up the field and past them, without turning with it first to aim a pass.
- **A ball by a line**: within `approach.line_distance` of a line the robot goes round to the outside of the ball and
  plays it back in, unless an opponent is at it.
- **Clean strikes**: an aimed pass or shot waits, up to `kick.good_wait`, for the ball to be where the kick policy strikes
  it cleanly (`kick.good_*`), unless an opponent is at the ball.
- **Cutting off**: behind an opponent that has the ball, the robot goes to a point between the ball and our goal
  (`approach.cut_off_lead`), rather than chase it.
- **Standing off**: a robot doesn't push into an opponent that has the ball (within `approach.hold_off_range` of it and
  no further from it than us, by `hold_off_lead`). It stands `hold_off_distance` from the ball on our goal's side, for up to
  `hold_off_time`, and with `hold_off_pickup` leaves the ball even when it is at its feet. Fighting for it is most of the
  contact between robots, and a kick with an opponent within 0.5 m misses by a median of 32° in NUSim, against 5° in
  space. `give_up_lead` also gives up a dribble to an opponent that is nearer the ball, and within `hold_off_own_goal` of our goal
  the ball is challenged for all the same. It stands in front of where the ball will be `hold_off_ahead` later, to stay in
  front of a dribbler, and takes them to still have a ball that has run up to `hold_off_slack` further ahead for
  `hold_off_stay`, unless this robot is nearer it. It neither dribbles nor strikes a ball it is leaving to them.
- **A contested ball**: with an opponent within `approach.opponent_distance` of it, the robot comes at the ball from the
  other side, rather than into them.
- **One robot on the ball**: a robot dribbling or kicking says so over the team message (`PlayBallState.has_ball`).
  A teammate at least as near the ball that says it has it is left to it: this robot stands off, watching, and gives
  the ball up if it was dribbling too.
- **Receiving**: a ball rolling at the robot (closing, passing within `incoming.radius`) is received standing; one that
  would pass further away, within `incoming.intercept_reach`, is walked to. It is met at the nearest point
  of its path, or further on if the ball would be past there before the robot (`incoming.intercept_speed`). `purpose::FieldPlayer` ranks the attacker
  by where a rolling ball will come to rest, so the robot a pass is played to becomes the attacker and runs this.

Everything is in the field frame {f}, where the goal we attack is at -x.

### Inspired by

The scoring isn't an implementation of any one paper, but is inspired by:

- [Stone and McAllester, _An Architecture for Action Selection in Robotic Soccer_ (2001)](https://www.cs.utexas.edu/~pstone/Papers/bib2html-links/AA01-keepaway.pdf): the further ahead of the opponents a teammate gets to a pass, the more likely it is to work, and each option is scored by its chance of working and what it is worth if it does.
- [Biswas et al., _CMDragons 2014 Extended Team Description_](https://ssl.robocup.org/wp-content/uploads/2019/01/2014_ETDP_CMDragons.pdf), section 3: choosing where to receive a pass by the chance it arrives times the chance of scoring from there, including whether an opponent can cut it off, how accurate it is and how open the goal is.
- [Neves et al., _A New Approach for Dynamic Strategic Positioning in RoboCup Middle-Size League_ (2015)](https://doi.org/10.1007/978-3-319-23485-4_43): utility maps for finding the best place to receive a pass.

A pass to a free teammate (no opponent within `decide.pass_free_distance`) is chosen a little sooner than its value alone
says (`decide.pass_free_bonus`). Aiming that leads to no kick within `aim.give_up`, as when the ball ends up beside the
feet, is given up and the ball walked up to again.

## Usage

Include `skill::Walk`, `skill::RLSkills` and this module in the role, and emit a `message::strategy::PlayBall` task. `purpose::Attack` does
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
- `message::skill::Receive`, `Dribble` or `GroundKick` task in the other phases
- `message::planning::DribbleTo` task in `DRIBBLE` instead, when `dribble.planner` is on: a dribble on the move goes
  through the dribble planner, which turns the ball no tighter than the policy holds it (holding the ball and aiming a
  pass still command the policy directly)
- `message::strategy::PlayBallState` every step: the phase, whether the robot is committed (has the ball, is
  receiving a pass or is kicking), where a through ball will stop, which `purpose::FieldPlayer` uses to keep it the attacker until it is done, and the
  teammate it is aiming a pass at, which `network::RobotCommunication` tells the team

## Dependencies

- Director
- A provider of `message::skill::Walk`
- `skill::RLSkills`, or other providers of its tasks
- `planning::MPCDribblePath` when `dribble.planner` is on
