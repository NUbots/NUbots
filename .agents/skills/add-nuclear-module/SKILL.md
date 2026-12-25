---
name: add-nuclear-module
description: Create a NUbots reactor or Director module, register it in a role and verify that its configuration, dependencies and tests are included.
---

# Add a NUClear module

Start with the [NUbook tutorial](https://nubook.nubots.net/guides/main/nuclear-tutorial/).
Find the target [role](../../../roles) and the nearest existing module. A calculation shared by reactors
can live in [shared/utility](../../../shared/utility) without another runtime component.

## Scaffold

From the repository root, choose the relevant [generator](../../../tools/module/generate.py) form.
Paths are relative to `module/`. Replace the example names before running.

```sh
./b module generate input/ExampleInput
./b module generate planning/Example --director
```

Both create `CMakeLists.txt`, `README.md`, `src/<Name>.hpp`, `src/<Name>.cpp` and `data/config/<Name>.yaml`.
The Director variant supplies a `BehaviourReactor` and configuration callback. Add the [provider and children](../nuclear-director/SKILL.md)
for the task. For ordinary events choose the [reaction inputs](../nuclear-reactors/SKILL.md).

## Connect and verify

1. Keep the path, namespace and class aligned. For `planning/Example` the class is `module::planning::Example`.
   Fill in the README with the inputs, outputs, dependencies and how to exercise the module.
2. Add `planning::Example` to the intended `nuclear_role(...)`. Preserve startup order and check each
   required publisher and provider. Check the simulator role independently.
3. Add a [regression](../write-cpp-test/SKILL.md) in `tests/`. Reconfigure with the role enabled and
   `-DBUILD_TESTS=ON`. [Module CMake](../../../nuclear/module/NUClearModule.cmake) forms the targets
   `planningExample` and, with test sources, `TestplanningExample`.
4. [Build the role](../build-run/SKILL.md) and [run the test](../run-tests/SKILL.md). Check the installed
   configuration and the initial trigger or root request. Registration alone cannot start a behaviour.
