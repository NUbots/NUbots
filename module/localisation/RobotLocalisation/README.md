# RobotLocalisation

## Description

Estimates the position and velocity of other robots on the field.

The module works by tracking multiple robots using a UKF filter for each. Each vision detection gets its own measurement covariance, built from its range from the camera (range error grows with range squared, as it comes from ground-projecting the robot's feet). Detections are gated against each track by squared Mahalanobis distance (`gate_chi2`) and assigned one-to-one, lowest distance first. A detection can only update a teammate's track if it is also within `teammate_association_distance` of it, as vision cannot tell teams apart; a detection that matches no track starts a new one, unless it is within a teammate track's `gate_chi2` gate, where it is taken to be that teammate seen further from its last report (teammates report at 2 Hz) rather than a new robot. Messages over the network from other robots are used to determine whether a tracked robot is a teammate or opponent and to update the filter.

Opponent tracks are removed when they have had no vision update for `max_track_age` seconds, or when they are within `merge_distance` of an older track or a teammate. `max_robot_tracks` optionally limits the number of opponent tracks, keeping those with the most vision updates. Teammates are kept while their team messages arrive, whether or not they are in view. One not heard from for `teammate_timeout` seconds is marked inactive with an unknown purpose, so strategy does not act on out of date messages, and is removed once vision has not seen it for that long either. No camera image is needed, so teammates are known even when vision is not running.

A teammate counts as active in its `Purpose` unless its message says it is penalised, or has fallen (`nubots_down`).

## Usage

Incluide this role to track other robots on the field.

## Consumes

- `message::vision::Robots` uses the robot position estimates from vision
- `message::input::RoboCup` uses teammate position from their WiFi message
- `message::localisation::Field` uses the field transformation matrix Hfw to get the location of the tracked robots in field space
- `message::support::FieldDescription` uses the field dimensions to determine whether the robot is outside the field (plus a given distance outside the field)
- `message::input::GameState` to get the robot's team colour for visualisation in NUsight

## Emits

- `message::localisation::Robots` contains filtered robot positions and velocity estimates
