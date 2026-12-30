# Attack

An attack-orientated robot position.

## Description

The attacker either dribbles the ball towards the goal to score or tackles the ball off an opponent if they have possession.

With `ball_skills: true` in `Attack.yaml` the ball is played with the mjlab ball-skill policies instead:
`strategy::PlayBall` walks to the ball, receives it, dribbles it, passes it to open teammates and shoots. The `robocup`
and `nusim/robocup` roles turn this on (`data/config/bin/`).

## Usage

Designed to be used by one robot as the main attacker.

## Consumes

- `message::purpose::Attack` a task telling the robot to be an attacking player.

## Emits

- `message::strategy::FindBall` to find the ball when it has not been seen for a while.
- `message::strategy::WalkToKickBall` when dribbling towards the goal, and `message::planning::KickTo` to kick
  (`kick_when`), unless `ball_skills` is on.
- `message::strategy::PlayBall` to play the ball with the ball-skill policies, when `ball_skills` is on.

## Dependencies

- Director
