# WalkToFieldPosition

## Description

Walks to the field position using localisation information.

Positions are kept on the field, so the robot never follows a ball that has gone out or waits outside the lines. Only beside a ball on the line that we may play can they be up to `field_border` outside, to stand behind it. A
robot that is over a line for any other reason comes back in before it goes anywhere else, past the side of a ball that is
in its way.

While the opponents take a free kick, throw-in, corner, goal kick or penalty, the rules keep us a centre circle's radius
from the ball. The position is then moved to the nearest legal one, and the robot walks around the ball to get there. It
also leaves our penalty area if the ball is in it, and the opponents' for their goal kick; the goalie goes to its goal
line, where it may stand. As every role walks to its place through this module, the rule holds for all of them.

When the teams walk on, robots go straight in from the touchline (`walk_on.entry`) before turning off to their places, and
the goalie waits for the others to go first (`walk_on.goalie_wait`).

A robot standing in its place makes way for another that comes within `make_way_distance`, and goes back afterwards. It
holds its ground when the ball is within `hold_ground_distance`, as a defender is there to be in the way, and the goalie
always does.

## Usage

Add this module to walk to a position on the field.

## Consumes

- `message::strategy::WalkToFieldPosition` Task requesting to walk to position on field
- `message::input::GameState` (optional) whose restart it is, and which
- `message::localisation::Ball` (optional) where the restart is taken
- `message::support::FieldDescription` (optional) the field's dimensions
- `message::localisation::Robots` (optional) the robots to make way for

## Emits

- `message::planning::WalkTo` Task requesting to walk to a point

## Dependencies

- Director
