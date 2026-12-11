# PlanLook

## Description

Sweeps the head through the configured yaw and pitch waypoints. On taking control, the scan starts from the
measured head angles and the nearest waypoint in the configured cycle. It eases to each waypoint at a bounded angular speed, then dwells for
`search_fixation_time`. A higher-priority head task can interrupt the sweep. On resuming, the planner reads the
current head angles again.

## Usage

Add this module to your role to make the robot look around when requested.

## Consumes

- `message::planning::LookAround` a Task requesting to run the search pattern to look around

## Emits

- `message::skill::Look` a Task requesting to look in a direction

## Dependencies

- Director
