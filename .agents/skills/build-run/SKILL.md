---
name: build-run
description: Configure, build or launch a NUbots target with ./b. Use to select a Docker platform, enable a role, resolve missing Ninja targets or check which executable and configuration will run.
---

# Build and run a role

See the [NUbook build system](https://nubook.nubots.net/system/foundations/build-system/).
Run `./b` from the repository root with uv and Docker available.
[Check the selected platform](../../../tools/target.py) with `./b target`. On a fresh local setup,
`./b target generic` selects the development image. `orinnx` targets the robot.
Worktrees with the same repository, target and local user can share the [Docker build volume](../../../tools/utility/dockerise/run.py).
Check for concurrent builds before reconfiguring or cleaning it.

## Select the executable

Compare [robocup](../../../roles/robocup.role) and [nusim/robocup](../../../roles/nusim/robocup.role).
To compile both without launching either, run

```sh
./b configure --set_roles robocup nusim-robocup
./b build -j2 -- robocup nusim-robocup
```

- [Configure](../../../tools/configure.py) uses hyphenated role names, supports quoted globs and keeps other
  selections. `./b configure -i` opens the picker. Pass CMake flags after `--`. Reconfigure after adding files.
- [Build](../../../tools/build.py) forwards targets to Ninja. Limit `-j` on memory-constrained machines.
  For an unknown target, check the selected roles and spelling before deleting build state.
- [Run](../../../tools/run.py) uses a slash-separated path under `bin/`. In a configured, isolated NUSim
  session, `./b run nusim/robocup` starts the simulator role. Confirm the endpoint first. The wrapper
  runs from the build directory, so resolve relative input paths there.

Check the installed [configuration layers](../nuclear-reactors/SKILL.md) and logs against the requested role.
For a code check without launching a role, [run the affected tests](../run-tests/SKILL.md).
For NUsight scripts use [`./b yarn`](../../../tools/yarn.py) from the same repository root.
