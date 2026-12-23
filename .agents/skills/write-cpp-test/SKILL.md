---
name: write-cpp-test
description: Write NUbots Catch2 tests for calculations, modules, NUClear reactions and Director behaviour. Use for regressions involving timing, task ownership, priority or cancellation.
---

# Write a C++ regression

Choose an observable failure and the smallest layer that can reproduce it. Run the case on the failing
revision, apply the fix and [run the same case and its suite](../run-tests/SKILL.md).

## Choose the test location

- A shared utility belongs under [shared/tests/utility](../../../shared/tests/utility) in `TestShared`.
- Put module cases in `tests/`. For example, [PlanWalkPath.cpp](../../../module/planning/PlanWalkPath/tests/PlanWalkPath.cpp)
  compiles into `TestplanningPlanWalkPath`. Use Catch2 `TEST_CASE` names
  describing the result. Use `REQUIRE` for prerequisites and `CHECK` for independent outcomes.
  Choose a meaningful tolerance for floating-point boundaries.
- For a module bug, exercise the actual provider with synthetic inputs. Use [Director tests](../../../module/extension/Director/tests)
  for scheduler semantics. [Module CMake](../../../nuclear/module/NUClearModule.cmake) discovers test sources
  during configuration, links Catch2's main and copies `tests/data/` fixtures into the build's `tests/` directory.

## Test a Director transition

1. Start with [uses_state.cpp](../../../module/extension/Director/tests/uses_state.cpp) for competing requests
   or [run_reason.cpp](../../../module/extension/Director/tests/run_reason.cpp) for callback order.
   Install Director and the test reactor in a local PowerPlant with one worker for a deterministic trace.
2. The Director suite's [TestBase](../../../module/extension/Director/tests/TestBase.hpp) emits `Step<I>` on idle.
   Give the first request, competing request and withdrawal separate steps. Swap feedback and request order
   when readiness matters.
3. Record what runs and stops. Compare the entire event sequence after shutdown, including the absence of
   duplicates. Check who regains control after cancellation and whether a fresh request works.
4. For a deadline, [advance the NUClear clock](../../../module/extension/Director/tests/wait_task.cpp)
   just short of it and then across it. Test cancellation before expiry. Keep a real-time escape path
   when the simulated clock is frozen.
