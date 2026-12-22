# RobotCommunication

## Description

This module adds a communication schema that conforms to the official
robocup spec. It allows the robots to use this schema for internal communication.

The RoboCup message is created, and emitted to other robots over UDP. All UDP messages are received by every robot in the network.

UDP messages that have been emitted by the receiving robot are filtered out.

The information that has been received over UDP is then emitted locally.

A message goes every 0.5 s, and one more straight away when `strategy::PlayBall` starts aiming a pass or becomes ready
to receive one, so the pass handshake is quick. The NUbots team fields carry the player id a pass is for
(`nubots_pass_target`, tag 101), the player id this robot is ready for a pass from (`nubots_ready_for`, tag 102), and
whether it has the ball (`nubots_has_ball`, tag 103, sent straight away when it changes), whether the pass is a through ball and where it will
stop (`nubots_through_ball`, tag 104, and `nubots_pass_spot`, tag 105), and whether it has fallen (`nubots_down`, tag 106,
sent straight away when it changes);
`localisation::RobotLocalisation` puts them in the teammate's `Purpose`.

Team messages are sent on port `10000 + team_number` with a maximum payload size of 512 bytes. Messages are counted only during
Ready, Set, and Playing game states toward the 12000 message budget per game.

## Usage

Add this module to get information about other robots.

## Consumes

- `message::input::RoboCup` which contains data about the robot, including its state, current position and projected position.
- `message::behaviour::state::WalkState` which contains data about the robot's current movement.
- `message::input::GameState` which contains the current state of the game and penalised robots.
- `message::input::Sensors` which contains data from the robot's sensors, used to calculate its world position.
- `message::localisation::Ball` which contains information about the estimated position and velocity of the ball
- `message::localisation::Field` which contains information to convert values from world to field space
- `message::skill::Kick` which contains the direction and target of the robot's kick
- `message::strategy::PlayBallState` for the teammate a pass is being aimed at
- `message::behaviour::state::Stability` for whether the robot has fallen

## Emits

- `message::input::RoboCup` via UDP.
- `message::input::RoboCup` via local.

## Dependencies

- [Eigen Linear Algebra Library](https://eigen.tuxfamily.org/index.php)
