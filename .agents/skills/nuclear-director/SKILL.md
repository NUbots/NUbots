---
name: nuclear-director
description: Design, debug or review NUbots Director behaviours. Use for BehaviourReactor providers, task priority, Needs and Uses, cancellation, readiness, preemption and hand-back.
---

# Director behaviours

Read [NUbook on Director](https://nubook.nubots.net/system/foundations/director/) for the model.
Use [Behaviour.hpp](../../../shared/extension/Behaviour.hpp) for the C++ API and the linked tests for event order.
Paths below lead to executable examples. Start with the expected events at the end of each test.

## Trace one decision

In [robocup](../../../roles/robocup.role), [Soccer](../../../module/purpose/Soccer/src/Soccer.cpp) requests
`FindPurpose`. Its provider can request `Goalie`. The [Goalie providers](../../../module/purpose/Goalie/src/Goalie.cpp)
include PLAYING and READY guards and a fallback. In the PLAYING tracking branch, `LookAtBall` at priority 2 and
`LookAround` at 1 can both run. Their children compete for the same `Look` task.

- [StrategiseLook](../../../module/strategy/StrategiseLook/src/StrategiseLook.cpp) requests `Look` for a recent ball.
- [PlanLook](../../../module/planning/PlanLook/src/PlanLook.cpp) requests `Look` for a search position.
- To debug a stalled search, find the **next invocation** of the tracking provider that omits its `Look` child.
  Check parent updates as well as ball messages. A timestamp crossing the timeout cannot wake a reaction.

Identify the installed task **type**, including aliases such as `GoalieTask`.

Several `Provide<T>` reactions, in any module, form one provider group (`ProviderGroup`) that serves one task at a
time. For a new request, Director takes the first [enabled provider](../../../module/extension/Director/src/director/solve.cpp)
in registration order (source, then role order) whose `When` and `Needs` are met, so put specific conditions before
a general fallback. `Start<T>`/`Stop<T>` belong to the group, not a provider. Eligibility changes don't move a
running task: the new choice is made when the parent next emits `T`, so emit it every run if the provider must
track a state. [Example](../../../module/extension/Director/tests/disabled_provider.cpp)

## Decide what belongs to Director

Ordinary `emit(...)` publishes a message. `emit<Task>(...)` requests work through Director.
The [provider scope](../../../shared/extension/behaviour/ProviderScope.hpp) determines parentage.

- Trace `emit<Task>` calls between `BehaviourReactor` providers. Purpose usually starts the tree. A strategy can
  request a skill directly or delegate to a planner. Follow the selected skill to see whether it requests
  actuation or publishes a platform command itself. Director arbitrates only the tasks it receives.
- Outside a provider, a request is a root. It persists until replaced, completed or explicitly withdrawn,
  e.g. `emit<Task>(std::unique_ptr<FallRecovery>(nullptr));`. Moving a child emit into a separate sensor
  callback can accidentally create an independent root.
- Inside `Provide<T>`, emit the complete set of children wanted for this invocation. The set is submitted when
  the callback exits. An early return with no tasks releases previous children. It leaves the parent's request
  for `T` in place. [Task tree](../../../module/extension/Director/tests/simple_task_tree.cpp)
- `Start<T>` and `Stop<T>` run at group activation and deactivation. Use them for setup and cleanup.
  A new request can replace the current one without a stop/start pair. Keep children and eligibility constraints
  on `Provide<T>`. [Lifecycle](../../../module/extension/Director/tests/start_stop.cpp)

## Choose the dependency

- **Require control** with `Needs<T>` if the parent cannot work without a resource. Director checks needs
  recursively. Still emit the child task. [Losing a need](../../../module/extension/Director/tests/needs_priority_loss.cpp)
  can stop the entire provider.
- **Observe a child** with `Uses<T>` if the parent can keep working while the child is queued. This reads state
  without requesting or reserving the child. [Queue and hand-back](../../../module/extension/Director/tests/uses_state.cpp)
- **Gate eligibility** with `When<State, std::equal_to, State::VALUE>`. Identify where the state is published,
  including its initial value: a guard whose state was never emitted is false. [Blocking](../../../module/extension/Director/tests/when_blocking.cpp)
- **Allow one child to be skipped** with `emit<Task>(std::make_unique<T>(), priority, true)`.
  [Required siblings](../../../module/extension/Director/tests/entire_task.cpp) must be schedulable together.
  [Optional tasks](../../../module/extension/Director/tests/optionals_are_optional.cpp) are tried separately.

`Needs<T>` extends `Uses<T>` and adds the reservation, so don't declare both. Read its state as a `const Uses<T>&`
argument ([example](../../../module/extension/Director/tests/done_ladder.cpp)). Before the current pack, the
requester may have no request (`NO_TASK`), a blocked request (`QUEUED`) or control (`RUNNING`). `done` is group state. It does not identify who ran the child.
Verify that the role installs a provider before querying `Uses<T>`. The [missing provider test](../../../module/extension/Director/tests/missing_provider.cpp)
covers task emission only. `Uses<T>::get` currently reads `group_info->done` before checking for null. An absent group can crash.

## Resolve contention

Compare the branches where they diverge at their closest common ancestor. A required branch beats an optional
one. Otherwise higher sibling priority wins, with the incumbent winning a tie between competing branches.
Raising a leaf's priority cannot outrank a rival root. See [priority comparison](../../../module/extension/Director/src/director/challenge_priority.cpp)
and [equal priorities](../../../module/extension/Director/tests/equal_first_best.cpp).

In [needs_priority_loss.cpp](../../../module/extension/Director/tests/needs_priority_loss.cpp) a priority-50
provider needs two resources. A priority-100 provider takes one. The first provider stops and releases the
second resource too. The shared resource stays active across the transfer. Check the expected trace before
putting per-request reset logic in `Start`.

## Handle every way a provider runs

[RunReason](../../../module/extension/Director/tests/run_reason.cpp) distinguishes `NEW_TASK`, `OTHER_TRIGGER`,
`SUBTASK_DONE`, `STARTED`, `STOPPED` and `PUSHED`. A [triggered provider](../../../module/extension/Director/tests/triggered_provider.cpp)
can run on assignment and on fresh input while active. `With<T>` alone never schedules another run.

- **Keep existing children** with `emit<Task>(std::make_unique<Continue>());` alone. Other tasks in that pack
  are ignored. [Compare an empty return](../../../module/extension/Director/tests/continue.cpp).
- **Finish** with `Done` alone. The parent runs again with `SUBTASK_DONE` and chooses the next pack.
  [A child completing](../../../module/extension/Director/tests/done_task.cpp) differs from
  [a root completing](../../../module/extension/Director/tests/root_done.cpp), which removes the root.
- **Wake later** with `Wait` at a `NUClear::clock` deadline. It can accompany [other children](../../../module/extension/Director/tests/wait_task_parallel.cpp).
  A [fresh trigger](../../../module/extension/Director/tests/wait_task_cancel_trigger.cpp) or
  [replacement task](../../../module/extension/Director/tests/wait_task_cancel.cpp) can cancel the pending wake.
  Preserve it with `Continue` or schedule the required deadline again. A [timer expiring](../../../module/extension/Director/tests/wait_task.cpp)
  also gives `SUBTASK_DONE`, so check which child actually completed.

## Verify the change

Use the [test recipe](../write-cpp-test/SKILL.md) and [run the cases](../run-tests/SKILL.md).
Exercise grant, replacement, preemption, release and resumption.
For runtime diagnosis, inspect [DirectorState](../../../shared/message/behaviour/Director.proto) in NUsight.
Check [NetworkForwarder](../../../module/network/NetworkForwarder/data/config/NetworkForwarder.yaml) for the active role.

**Check experimental paths separately.** A `Causing` provider promises to publish a state needed by another
provider’s `When` guard. The intended activation reason is `PUSHED`.
[Push handling](../../../module/extension/Director/src/director/run_task_pack.cpp) is incomplete in this revision.
The [Causing example](../../../module/extension/Director/tests/when_causing.cpp) and
[lowering a priority across nested needs](../../../module/extension/Director/tests/needs_joining_priority.cpp)
are hidden, allowed-to-fail cases. Prove the exact transition with a passing test before depending on it.
