---
name: nbs
description: Inspect, filter, trim, export or replay NUbots NUClear Binary Stream recordings. Use for missing message types, inconsistent rates, timestamp comparisons or reproducible offline inputs.
---

# Work with NBS recordings

See [NUbook recording and playback](https://nubook.nubots.net/guides/main/data-recording-playback/).
Identify the recording revision and inspect [logging configuration](../../../module/support/logging/DataLogging/data/config/DataLogging.yaml).
Use a working copy with fresh output names. The [decoder](../../../tools/utility/nbs/load_nbs.py)
may create an adjacent `.idx` file. Keep each index with its matching recording.

## Extract a small example

For a recording containing several seconds of `message.localisation.Ball`, run from the source root

```sh
./b nbs stats recordings/run.nbs
./b nbs stats -t recordings/run.nbs
./b nbs filter recordings/run.nbs -k message.localisation.Ball -o recordings/ball.nbs
./b nbs trim recordings/ball.nbs -s=+1s -e=+3s -o recordings/window.nbs
./b nbs json recordings/window.nbs --no-zeros > window.jsonl
```

- [Stats](../../../tools/nbs/stats.py) defaults to packet emission time. `-t` uses a payload field named
  `timestamp` where present. `time_of_measurement` is a separate field. Compare clocks before inferring delay.
- [Filter](../../../tools/nbs/filter.py) accepts dotted type names and quoted globs. Using `-k` alone selects
  matches. When combined with `-r`, keep rules restore matches after removal.
- [Trim](../../../tools/nbs/trim.py) uses the input's [index timestamps](../../../tools/utility/nbs/nbs_packet.py)
  by default. The window above starts one second after the first filtered packet. Both endpoints are inclusive.
  [JSON export](../../../tools/nbs/json.py) writes one object per line with emission time in microseconds.
  Check packet counts and first and last times before interpreting the result.

If decoding fails before the file opens, check the [optional dependencies](../../../tools/nbs/__init__.py)
and the `protoc` on the launcher's path. The [type registry](../../../tools/utility/nbs/protobuf_types.py)
builds Python bindings from this checkout at import time. A compiler/runtime mismatch can affect every file.

## Replay inputs

Confirm the [playback role](../../../roles/data/playback.role) contains the module under test. Select inputs in
[NBSPlayback.yaml](../../../module/tools/NBSPlayback/data/config/NBSPlayback.yaml) and avoid replaying the
outputs being recomputed. The role includes networking. In an isolated session, build `data-playback` and use
`./b run data/playback recordings/run.nbs` with a path visible from the build directory.
For an unknown message type, check [schema history](../add-message/SKILL.md) before rewriting a recording.
