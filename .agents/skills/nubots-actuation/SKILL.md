---
name: nubots-actuation
description: Trace or change Booster K1 motion in NUbots, including Look, Walk, Kick, GetUp, CUSTOM policies, Servos ownership, mode transitions and HardwareIO. Compare robot and NUSim command paths.
---

# K1 actuation

Start with the installed [robot](../../../roles/robocup.role) or [NUSim](../../../roles/nusim/robocup.role) role.
Draw the path from [Director](../nuclear-director/SKILL.md) task to SDK call. Mark where `emit<Task>` becomes an
ordinary message. Director can arbitrate requests for the same task type. Two different tasks that ultimately
write the same motor can still conflict.

## Trace the current paths

- On the robot, [Walk](../../../module/skill/Walk/src/Walk.cpp) requests SOCCER on start, sends `BoosterWalk`
  and requests zero velocity on stop. [VisualKick](../../../module/skill/VisualKick/src/VisualKick.cpp)
  and [GetUp](../../../module/skill/GetUp/src/GetUp.cpp) also use firmware commands.
- In NUSim, [SimK1Walk](../../../module/skill/SimK1Walk/src/SimK1Walk.cpp),
  [SimK1Kick](../../../module/skill/SimK1Kick/src/SimK1Kick.cpp) and
  [SimK1GetUp](../../../module/skill/SimK1GetUp/src/SimK1GetUp.cpp) compete for one
  [whole-body Servos task](../../../shared/message/actuation/Servos.proto).
  The [Servos provider](../../../module/actuation/Servos/src/Servos.cpp) forwards the winning packet.
- Both roles install [Look](../../../module/skill/Look/src/Look.cpp). Its `BoosterHeadRot` reaches
  [HardwareIO](../../../module/platform/Booster/HardwareIO/src/HardwareIO.cpp). SimK1Walk also caches it and
  writes the head joints. Account for both consumers when changing head ownership.

## Review a change

1. Reuse the existing task for a contested resource. New low-level skills should submit `Servos` from the
   active provider. Keep SDK calls in HardwareIO. A separate raw command, cache or mode request can bypass
   the arbiter. Check for an existing provider before adding a forwarding reaction.
2. Verify requested and reported modes separately. HardwareIO suppresses walk and head RPCs while entering
   PREP. Its low-level callback forwards the supplied vector. Check the producer's mode and packet independently.
3. Check the [LowCmd contract](../../../shared/message/booster/BoosterLowCmd.proto). A CUSTOM serial policy
   needs all 22 entries in SDK joint order, including serial ankles. Check units, finite targets, limits and
   gains. A two-joint update alone cannot stand in for this packet.
4. Test loss and return of ownership with synthetic feedback. Capture the last command before preemption,
   any commands during recovery and the first after hand-back. Check that an old target or mode request
   cannot restart motion after cancellation.

For recovery, trace [FallRecovery](../../../module/strategy/FallRecovery/src/FallRecovery.cpp) through
[GetUpPlanner](../../../module/planning/GetUpPlanner/src/GetUpPlanner.cpp). Deliver firmware readiness both before
and after task activation, then repeat it. Check for one request, completion on return to ready and clean
cancellation. NUSim exercises a different GetUp implementation.
