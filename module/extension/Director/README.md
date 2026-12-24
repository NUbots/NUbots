# Director

## Description

Director coordinates behaviours by deciding **which request for a task gets control** and
**which provider can carry it out**. Independent tasks can run together. For example, the robot can
walk while looking for the ball.

In a `BehaviourReactor`, `emit<Task>` requests work and `on<Provide<T>>()` registers a reaction that can
handle a task of type `T`. All providers for `T` belong to one group, even across modules. The group
serves one active request at a time.

## How a request gets control

1. **Build the tree.** A request made outside a provider is a root task. Inside a provider, requests
   become children of the current task. When the callback returns, the
   [Behaviour extension](../../../shared/extension/behaviour/ProviderScope.hpp) submits those children
   together as a [task pack](src/director/run_task_pack.cpp).
2. **Check eligibility.** Director [checks providers](src/director/solve.cpp) in registration order.
   `When` restricts the states in which a provider can run. `Needs` requires that it can take control of a
   dependency. The provider still has to request that child.
3. **Resolve conflicts.** Director [compares competing branches](src/director/challenge_priority.cpp) where
   they diverge. Required work takes precedence over optional work. Among otherwise equal branches the
   higher sibling priority wins. The current owner keeps control on a tie. Director must be able to run all
   [required children](tests/entire_task.cpp) in a pack together. It tries each
   [optional child](tests/optionals_are_optional.cpp) separately.
4. **Release control.** A new task pack replaces the provider's previous child requests. Omitting a
   child releases it. Emitting [`Continue`](tests/continue.cpp) alone keeps the previous set.
   When a group becomes available, Director [reconsiders queued requests](tests/uses_state.cpp).

A provider can request another run at a deadline with [`Wait`](tests/wait_task.cpp). When a child emits
[`Done`](tests/done_task.cpp), Director runs the parent again to choose what happens next. A
[completed root](tests/root_done.cpp) leaves the tree.

## Where task ownership ends

The role selects the modules available to handle a request. Compare two providers of the same `Walk` task.

- In [robocup](../../../roles/robocup.role), [Walk](../../skill/Walk/src/Walk.cpp) publishes a
  `BoosterWalk` message for HardwareIO.
- In [nusim/robocup](../../../roles/nusim/robocup.role), [SimK1Walk](../../skill/SimK1Walk/src/SimK1Walk.cpp)
  requests a `Servos` subtask. Director can arbitrate that request against a kick or get-up.
  [Servos](../../actuation/Servos/src/Servos.cpp) publishes the selected `BoosterLowCmd` for HardwareIO.

Director arbitrates requests by task type. It cannot infer from two ordinary messages that both would
move the same joint. To make those behaviours compete, have them request the same task type.

## Usage

Generate a module with the `--director` flag.

```bash
./b module generate <module_name> --director
```

This sets up a `BehaviourReactor` and configuration callback. Add the provider and its tests for your task.
See [Director in NUbook](https://nubook.nubots.net/system/foundations/director/) for the behaviour model
and the [Director engineering guide](../../../.agents/skills/nuclear-director/SKILL.md) for a worked example and tests.

## Dependencies

- The [Behaviour extension](../../../shared/extension/Behaviour.hpp)
