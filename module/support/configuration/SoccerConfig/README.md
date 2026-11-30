# SoccerConfig

## Description

Loads soccer field dimensions from configuration and publishes a `FieldDescription` message used by localisation,
vision, and behaviour modules.

In addition to copying field constants from YAML, the module computes derived values such as goalpost positions and
goalpost top height.

## Usage

Include this module in roles that require field geometry.

The module listens to configuration updates for `FieldDescription.yaml` and re-emits an updated
`message::support::FieldDescription` when the file changes.

Configuration files are located at:

- `module/support/configuration/SoccerConfig/data/config/FieldDescription.yaml`

`field_type` selects which entry in `presets` (`lab`, `old_lab`, `small`, `runswift`, `l1`, `l3`, `5v5`) supplies the
field dimensions. Values that don't vary by field (ball radius, goalpost shape and size) are top-level keys shared by
all presets. `LineWidth`, `GoalNetHeight` and `BorderStripMinWidth` are top-level defaults that a preset may override.
To use a different field on one robot, add a per-robot `FieldDescription.yaml` containing just `field_type: <name>`.

Key configured values include field size, line width, goal dimensions, penalty area dimensions, and ball radius.

## Consumes

- `extension::Configuration` from `FieldDescription.yaml`

## Emits

- `message::support::FieldDescription`
