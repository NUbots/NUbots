# Director

## Description

See [Director in NUbook](https://nubook.nubots.net/system/foundations/director/) for the behaviour model.
The [Director engineering guide](../../../.agents/skills/nuclear-director/SKILL.md) links each decision to local tests.

This module triggers on `BehaviourTasks` from the Behaviour extension and turns them into a `DirectorTask` TaskPack for the `run_task_pack` function. This function:

- Checks if the Provider is active, otherwise it cannot make subtasks
- Handles Done tasks
- Schedules any Wait tasks
- Clears any null tasks, clears root tasks
- Check priority changes and test challenges in the tree
- Removes tasks that were in the last task pack for this Provider, but are now gone
- Handle optional tasks
- Update subtasks for the Provider

## Usage

The easiest way to use the Director in a module is to generate the module using the `--director` flag:

```bash
./b module generate <module_name> --director
```

This sets up a BehaviourReactor and configuration callback. Add the provider and its tests for your task.

## Dependencies

- The Behaviour extension
