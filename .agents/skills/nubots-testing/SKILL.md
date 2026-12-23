---
name: nubots-testing
description: Configure and run focused NUbots builds, CTest and Catch2 cases. Use when reproducing a behaviour failure, writing Director tests, checking a role or interpreting a green test result.
---

# Build and test NUbots

See [NUbook build system](https://nubook.nubots.net/system/foundations/build-system/) and the
[CI workflow](../../../.github/workflows/nubots.yaml). Run `./b` from the repository root. On a new development
machine with Docker and uv, `./b target generic` selects the host toolchain. `orinnx` is for the robot.
Check the existing target and [shared build volume](../../../tools/utility/dockerise/run.py) before switching
or configuring concurrent worktrees.

## Run the Director suite

Enable a role that installs Director. The following adds the robot role to the selected build and enables tests.
Use a host build. The test executable runs a local PowerPlant without starting the role.

```sh
./b configure --set_roles robocup -- -DBUILD_TESTS=ON
./b build -j2 -- TestextensionDirector
./b tests list
./b tests run TestextensionDirector
```

[CTest filtering](../../../tools/tests.py) uses a regular expression on the registered executable name.
Check that at least one test actually ran. To select Catch2 cases, use `./b shell` and run the binary from
the build directory. Start the shell from the repository root.

```sh
cd ../build
./module/extension/Director/TestextensionDirector "[director][uses]"
./module/extension/Director/TestextensionDirector "[director][.]"
```

The `[.]` filter explicitly selects hidden cases. Cases tagged `[!mayfail]` can fail with a successful exit
status. Read the assertion summary. Keep these results separate from the default suite.

## Write a behavioural regression

Use [uses_state.cpp](../../../module/extension/Director/tests/uses_state.cpp) for preemption and
[run_reason.cpp](../../../module/extension/Director/tests/run_reason.cpp) for callback order.
For timeouts, [advance the NUClear clock](../../../module/extension/Director/tests/wait_task.cpp) explicitly.

1. Choose the narrowest test. Put scheduler semantics in Director tests, module behaviour under the affected
   module's `tests/`, and utility tests under [shared/tests](../../../shared/tests). For a module bug, exercise
   the real provider with synthetic messages.
2. In Director tests, [TestBase](../../../module/extension/Director/tests/TestBase.hpp) advances `Step<I>`
   on idle. Use separate steps for each input. Install Director and the test reactor in a PowerPlant with
   one worker for deterministic event order.
3. Record observable events. Assert the sequence including releases and absence of duplicate commands.
   Swap the order of the request and feedback. Include cancellation while waiting and a fresh request.
4. Rerun configuration after adding files. [Module CMake](../../../nuclear/module/NUClearModule.cmake)
   generates `Test` plus the module target name. Rebuild the test before rerunning CTest.

For role changes use `./b configure --set_roles robocup nusim-robocup` and
`./b build -j2 -- robocup nusim-robocup`. The nested binary name for `./b run` is `nusim/robocup`.
`./b configure -i` opens the role picker. `./b unused` writes a generated role for modules absent from existing roles.
Use `./b format --check --verbose` for formatting. Report which checks actually ran.
