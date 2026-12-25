# Working on NUbots

NUbots runs RoboCup behaviours on the Booster K1 and in NUSim. C++20 modules use NUClear.
[NUbook](https://nubook.nubots.net/) explains the design. Use the role, implementation and tests in this checkout
to establish what actually runs. Some examples in the handbook describe previous robots.

## How Director coordinates behaviour

[Director](module/extension/Director/README.md) is the NUbots behaviour framework built on NUClear.
A **task** requests work, such as looking in a particular direction. A **provider** is a NUClear reaction
that can do that work or request subtasks. Those requests form a tree. Director decides which requests
can run together and which branch takes control when two branches need the same task type.

For example, [Goalie](module/purpose/Goalie/src/Goalie.cpp) can request both `LookAtBall` and `LookAround`.
Both providers can run, but their children compete for the same `Look` task. Tracking wins because
`Goalie` gives `LookAtBall` priority 2 and `LookAround` priority 1. When the tracking provider runs
again and omits `Look`, Director can give control back to search.

The directories in [module/](module) describe responsibilities. Purpose sets the goal, strategy chooses an
approach, planning computes targets and skills execute them. A skill can request an actuation task or send
a command directly to the platform. Input, vision and localisation publish observations for these decisions.

To trace a task of type `T`, follow `emit<Task>` to `Provide<T>`. Ordinary `emit` publishes a message
without asking Director for control.

## Before changing a behaviour

1. Identify the executable. Compare [robocup](roles/robocup.role) and [nusim/robocup](roles/nusim/robocup.role).
   A provider in the source tree may be absent from the role. Keep the startup order in the role file.
2. Follow one request from its emitter through the selected providers to its effect. Find the competing request,
   the event that releases control and what runs next. Search for C++ type aliases as well as message names.
3. Find a test for that transition. When fixing a bug, reproduce the event order that failed and check the
   hand-back. Describe which role and configuration you verified and what remains untested.

For an unfamiliar module, `./b blackbox strategy/StrategiseLook planning/PlanLook skill/Look` draws
[inputs and outputs](tools/blackbox/__init__.py). The scanner can collapse repeated declarations or miss
templates. Confirm ownership in the providers and role.

## Engineering guides

Use the guide for the task at hand. Each link opens a standalone skill or local reference.

- **Behaviour and events** — [Director ownership and priorities](.agents/skills/nuclear-director/SKILL.md),
  [NUClear reactions and configuration](.agents/skills/nuclear-reactors/SKILL.md).
- **New components** — [Add a module](.agents/skills/add-nuclear-module/SKILL.md),
  [add or evolve a message](.agents/skills/add-message/SKILL.md).
- **Code conventions** — [C++](.agents/skills/cpp-style/SKILL.md), [Python and `./b` tools](.agents/skills/python-style/SKILL.md).
- **Build and verify** — [Build and run a role](.agents/skills/build-run/SKILL.md),
  [write a C++ test](.agents/skills/write-cpp-test/SKILL.md), [run tests](.agents/skills/run-tests/SKILL.md).
- **Investigate** — [Inspect and replay NBS recordings](.agents/skills/nbs/SKILL.md),
  [NUsight client, server and generated bindings](nusight2/CLAUDE.md).

## Working conventions

- Use [`./b`](README.md) from the repository root. Most commands run inside Docker. Check the active target
  before configuring. Worktrees can share the same [build volume](tools/utility/dockerise/run.py).
- Reuse existing tasks, [messages](shared/message), [utilities](shared/utility) and [extensions](shared/extension).
  Follow each module's `README.md`, then check its `src/` and `data/config/` for differences.
- Keep changes focused. Update examples alongside changes to the contracts they demonstrate. Use Australian
  English in new prose and identifiers, preserving existing API names.
- Start with offline tests. Running a role can connect to a robot. Keep deployment and physical motion separate
  from local verification.
