# Overview

## Description

Builds a periodic high-level status packet for NUsight.

The module combines localisation, game state, walk/kick intent, battery/voltage, and recent-vision timing into a
single `Overview` message that can be forwarded to NUsight.

## Usage

Install this module together with the producers of the input messages below.

The module:

- Emits an overview twice a second
- Reports the latest camera image time, and tracks when a ball or goal was last detected
- Emits the message to NUsight through `NetworkForwarder`.

## Consumes

- `message::support::GlobalConfig` (optional): player id
- `NUClear::message::CommandLineArguments` (optional): role/binary name
- `message::input::Sensors` (optional): battery, voltage, robot transform
- `message::localisation::Field` (optional): robot field transform and covariance
- `message::localisation::Ball` (optional): ball field position and covariance
- `message::skill::Kick` (optional): kick target
- `message::input::GameState` (optional): game mode, phase, penalty reason
- `message::behaviour::state::WalkState` (optional): walk velocity command
- `message::purpose::Purpose` (optional): the soccer position the robot has taken
- `message::support::FieldDescription` (optional): the field the robot is playing on, which NUsight's localisation view draws when its "Field Type" is "Auto (from robot)". It is emitted only when the config loads, normally before NUsight connects, so it is resent in every overview
- `message::input::Image` (optional): its timestamp is the last camera image time
- `message::vision::Balls` (trigger): updates last seen ball time when non-empty
- `message::vision::Goals` (trigger): updates last seen goal time when non-empty

## Emits

- `message::support::nusight::Overview`
