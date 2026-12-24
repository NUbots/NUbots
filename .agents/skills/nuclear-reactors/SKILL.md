---
name: nuclear-reactors
description: Write or debug NUbots NUClear reactions, message flow, scheduling and YAML overrides. Use for missing callbacks, stale inputs, races or configuration reloads.
---

# NUClear reactors

Read [NUbook on NUClear](https://nubook.nubots.net/system/foundations/nuclear/). Start with the reaction's
`on<...>` declaration. For a `BehaviourReactor`, also check [Director eligibility](../nuclear-director/SKILL.md).

## Determine what makes the callback run

- `Trigger<T>` schedules work on arrival. `With<T>` reads cached data when work is scheduled. A required input
  that has never arrived can prevent execution. `Optional<With<T>>` allows absence, so handle the null case.
- For example, [Sensors](../../../module/input/Sensors/src/Sensors.cpp) runs on `RawSensors`, requires
  `BoosterOdometry` and tolerates missing `BoosterOdometryTwist`. Sending odometry alone after the first raw
  sample does not reprocess that sample. Test both arrival orders.
- For timeouts, identify what wakes the callback when the input goes silent. Check parent reissues, `Every` or
  Director `Wait`. Reading `NUClear::clock::now()` alone cannot schedule a wake-up.
- `Priority::HIGH` affects NUClear scheduling. Director task priority is a separate decision.

For new components, see [module scaffolding](../add-nuclear-module/SKILL.md) and
[message definitions](../add-message/SKILL.md).

## Prefer NUClear synchronisation

- Pass data between reactions with messages and `Trigger<T>` or `With<T>` where possible.
- For shared mutable state, put the same `Sync<Group>` on every reader and writer, including configuration
  reloads. [WhistleDetection](../../../module/input/WhistleDetection/src/WhistleDetection.cpp) uses
  `Sync<WhistleDetection>` so reconfiguration cannot close the audio device during a read.
- Use `Single` when dropping extra invocations of one busy reaction is acceptable. It cannot serialise
  two different reactions.
- `Sync` only covers participating reactions. For an external SDK callback, prefer copying the data into
  a message and handling it in NUClear. Reserve an explicit mutex for unavoidable shared access across
  that boundary and document what it protects.

## Resolve the actual configuration

[Configuration.hpp](../../../shared/extension/Configuration.hpp) merges the default, platform, hostname, robot alias
and binary in that order. Later scalar and sequence values replace earlier ones. Maps merge recursively.
The binary path comes from the launch command. [`./b run`](../../../tools/run.py) prefixes `bin/`, so
`nusim/robocup` can load `data/config/bin/nusim/robocup/Foo.yaml`. Check the actual invocation on the robot.

Compare the files in the running build with the source. Check that the role installs the module and FileWatcher.
On reload, rebuild collections instead of accumulating duplicate values. Verify with two identical reloads.
