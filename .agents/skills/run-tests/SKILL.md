---
name: run-tests
description: Build, select and interpret NUbots C++ tests with CTest and Catch2. Use for focused regressions, missing suites, hidden cases or a green result with no tests executed.
---

# Run NUbots tests

Use a [host build](../build-run/SKILL.md). Enable tests and a role containing the affected module.
For example, the following runs Director tests without launching the robot role.

```sh
./b configure --set_roles robocup -- -DBUILD_TESTS=ON
./b build -j2 -- TestextensionDirector
./b tests list
./b tests run TestextensionDirector
```

[CTest](../../../tools/tests.py) filters **executable names** using a regular expression. Confirm a match and
the number run. `./b tests list` can list unbuilt targets. For a full run, build all configured targets with
`./b build -j2` before `./b tests run -j2`. The [CI workflow](../../../.github/workflows/nubots.yaml)
also checks formatting and unused modules.

## Narrow to a Catch2 case

Start `./b shell` from the source root and run the executable from its configured working directory.

```sh
cd ../build
./module/extension/Director/TestextensionDirector "[director][uses]"
./module/extension/Director/TestextensionDirector "[director][.]"
```

The first filter exercises [Uses](../../../module/extension/Director/tests/uses_state.cpp).
The second selects hidden cases. Cases tagged `[!mayfail]` can fail with a successful exit status.
Read the assertion summary and report these separately from the default suite.

If nothing ran, check the active target, `BUILD_TESTS`, role membership and the [test location](../write-cpp-test/SKILL.md).
Reconfigure after adding test sources and rebuild after edits. Check `tests_output/` for logs from the wrapper.
