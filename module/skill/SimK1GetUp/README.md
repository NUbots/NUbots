# K1 get-up

The K1 uses the same serial joint controller in NUSim and on the robot. Pair `skill::SimK1GetUp` with
`skill::Walk`, `actuation::Servos`, `planning::GetUpPlanner` and `strategy::FallRecovery`.

The walk policy braces during the fall. Once the robot has settled for `settle_time_ms` in
[GetUpPlanner.yaml](../../planning/GetUpPlanner/data/config/GetUpPlanner.yaml), the planner selects the get-up
from the direction of gravity in the torso frame. Director gives recovery priority over walking. Stop Play and
operator idle suspend the game purpose while recovery stays active.

## Policies

- Face down uses `bhuman_forward.onnx`, adapted from B-Human's
  [K1_fast_standup.onnx](https://github.com/bhuman/MachineLearning/blob/c3fed817e6e8fd06418bea824b1f1ab0157379d2/IsaacGymRL/pre-trained/GetUp/Additional%20Policies/K1_fast_standup.onnx)
  and [motorParameters_k1.cfg](https://github.com/bhuman/MachineLearning/blob/c3fed817e6e8fd06418bea824b1f1ab0157379d2/IsaacGymRL/pre-trained/GetUp/Additional%20Policies/motorParameters_k1.cfg).
  The adapter uses absolute joint angles in K1 serial order and returns motor targets and action feedback.
  The gain conversion and the −3 rad simulated hip-pitch limit are specific to this recovery.
- Other orientations use the existing `getup.onnx` policy.

The face-down policy holds the head target and blends from the last driven position, starting with the legs.
Both policies limit joint-target changes to 16° per 20 ms tick. After the knees extend and the torso stays
upright and quiet, Walk clears its history and blends back to the current command. Stale or invalid feedback,
failed inference or a rise exceeding `recovery_timeout` switches the joints to damping until assisted upright
or the recovery task is cancelled.

The hip range, impact loads and acceleration limits still need physical K1 validation.

[Upstream notice](B-Human-LICENSE.txt) · [Apache License 2.0](Apache-2.0.txt)
