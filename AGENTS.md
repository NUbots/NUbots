# Working on NUbots

NUbots runs RoboCup behaviours on the Booster K1 and in NUSim. C++20 modules use NUClear.
[NUbook](https://nubook.nubots.net/) explains the design. Use the role, implementation and tests in this checkout
to establish what actually runs. Some examples in the handbook describe previous robots.

## Find the owner

In [module/](module), purpose chooses the objective, strategy decomposes it, planning chooses targets and
skills execute them. Actuation arbitrates low-level commands through Director. Platform modules talk to the SDK.
Follow the active providers to see which layers a given path uses. Input, vision and localisation publish
observations consumed across these layers.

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

Open the relevant guide when working in these subsystems. The skills are ordinary Markdown files.

- [Director](.agents/skills/nuclear-director/SKILL.md) compares task ownership, priorities, provider lifetimes and cancellation.
- [NUClear reactors](.agents/skills/nuclear-reactors/SKILL.md) covers triggers, cached data, concurrency, messages and configuration.
- [K1 actuation](.agents/skills/nubots-actuation/SKILL.md) traces firmware commands and low-level joint ownership.
- [Perception](.agents/skills/nubots-perception/SKILL.md) traces frames, timestamps and data sources through to behaviour.
- [Build and tests](.agents/skills/nubots-testing/SKILL.md) gives focused build commands and a Director test recipe.
- [NUsight](nusight2/CLAUDE.md) covers the TypeScript client, server and generated protobuf bindings.

## Working conventions

- Use [`./b`](README.md) from the repository root. Most commands run inside Docker. Check the active target
  before configuring. Worktrees can share the same [build volume](tools/utility/dockerise/run.py).
- For a quick check, `./b build -j4` builds configured targets, `./b tests list` shows registered suites and
  `./b format --check --verbose` checks formatting. See the test guide for prerequisites and narrower checks.
- Reuse existing tasks, [messages](shared/message), [utilities](shared/utility) and [extensions](shared/extension).
  Follow each module's `README.md`, then check its `src/` and `data/config/` for differences.
- Keep changes focused. Update examples alongside changes to the contracts they demonstrate. Use Australian
  English in new prose and identifiers, preserving existing API names.
- Start with offline tests. Running a role can connect to a robot. Keep deployment and physical motion separate
  from local verification.
