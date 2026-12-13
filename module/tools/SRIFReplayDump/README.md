# SRIFReplayDump

## Description

Prints every `Field` on stdout as one line, stamped with the NUClear clock, which during SEQUENTIAL NBS playback is the
log time of the message being replayed:

```
FIELD <time [us]> <Hfw x> <Hfw y> <Hfw yaw> <cov xx> <cov xy> <cov xyaw> <cov yy> <cov yyaw> <cov yawyaw> <localised>
```

## Usage

Used by `roles/srif/replay.role`, which `./b srif score` and `./b srif tune` run to evaluate FieldLocalisationSRIF
parameters offline.

## Consumes

- `message::localisation::Field`

## Emits

Nothing; it writes to stdout.

## Dependencies
