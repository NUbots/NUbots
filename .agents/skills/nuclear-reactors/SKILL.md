---
name: nuclear-reactors
description: Write or debug NUbots NUClear reactions, message flow, scheduling and YAML overrides. Use for missing callbacks, stale inputs, races or a new module.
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
- `Single` can drop another invocation of the same reaction while it has work outstanding. For mutable state
  shared by several reactions, check all readers and writers, including configuration reloads. `Sync<Group>`
  serialises reactions using that group. External SDK threads need their own synchronisation.
- `Priority::HIGH` affects NUClear scheduling. Director task priority is a separate decision.

## Add or change a module

`./b module generate planning/Example --director` creates a `BehaviourReactor` and configuration callback.
Add the provider and tests yourself. Omit `--director` for an ordinary reactor. Install the module in the intended
role and rerun configuration after changing the file list. Check the [generator](../../../tools/module/generate.py)
and [module layout](../../../nuclear/README.md).

Edit shared protobuf definitions under [shared/message](../../../shared/message). Check consumers, including NUsight
and recordings, before changing field semantics. Preserve existing field numbers. The build generates C++ bindings.
Use `./b build -m` only for a deliberate full message rebuild. See [NUsight](../../../nusight2/CLAUDE.md) for TypeScript.

## Resolve the actual configuration

[Configuration.hpp](../../../shared/extension/Configuration.hpp) merges the default, platform, hostname, robot alias
and binary in that order. Later scalar and sequence values replace earlier ones. Maps merge recursively.
The binary path comes from the launch command. [`./b run`](../../../tools/run.py) prefixes `bin/`, so
`nusim/robocup` can load `data/config/bin/nusim/robocup/Foo.yaml`. Check the actual invocation on the robot.

Compare the files in the running build with the source. Check that the role installs the module and FileWatcher.
On reload, rebuild collections instead of accumulating duplicate values. Verify with two identical reloads.
