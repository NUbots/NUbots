# Game Controller

## Description

Listens for RoboCup GameController UDP broadcast packets, converts them into NUClear messages, and maintains a canonical `message::input::GameState`.

The module also sends periodic reply packets back to the GameController.

## Usage

Install `module::input::GameController` in the powerplant.

This module is configured by `GameController.yaml` and consumes:

- `message::support::GlobalConfig` for `team_id` and `player_id`
- `message::input::Sensors` (optional) for the reply packet's pose and ball fields
- `message::localisation::Field` (optional) for the reply packet's pose field
- `message::localisation::Ball` (optional) for the reply packet's ball fields
- `message::behaviour::state::Stability` (optional) for the reply packet's fallen field

At runtime it:

- Listens for UDP broadcast packets on `receive_port`
- Accepts only supported packet version `20`
- Optionally filters incoming packets by source IP using `udp_filter_address`
- Tracks the sender address and sends reply packets to that address on `send_port`
- Sends a reply packet with the robot's fallen state, pose and ball estimate every 2 seconds

## Emits

- `message::input::GameState`
- `message::input::GameState::Phase`
- `message::input::GameState::Mode`
- `message::input::GameState::TeamColour`
- `message::input::GameEvents::Score`
- `message::input::GameEvents::GoalScored`
- `message::input::GameEvents::Penalisation`
- `message::input::GameEvents::Unpenalisation`
- `message::input::GameEvents::HalfTime`
- `message::input::GameEvents::KickOffTeam`
- `message::input::GameEvents::GamePhase`
- `message::input::GameEvents::GameMode`

Also sends UDP GameController reply packets via `emit<Scope::UDP>(...)`.

## Dependencies

- NUClear UDP networking (for broadcast receive and unicast reply)
