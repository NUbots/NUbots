# AGENTS.md

Guidance for coding agents in this repository.

## Overview

Software for NUbots' RoboCup humanoid soccer robots (Booster K1). C++20 on [NUClear](https://github.com/Fastcode/NUClear), a reactive pub/sub framework, plus NUsight2 (`nusight2/`), a TypeScript/React debugging web app.

Team documentation is in NUbook (`../NUbook/src/book/` or <https://nubook.nubots.net>). Read it only when the task needs it, e.g. `02-system/01-foundations/05-mathematics.mdx` for transform naming, or `02-system/02-subsystems/` for the subsystem you are changing.

## Commands

Everything runs through `./b`, which re-executes inside the Docker build container. `./b target <platform>` picks the image once (`generic` for a dev machine, `orinnx` for the robot).

```sh
./b configure [-i] [-- -DBUILD_TESTS=ON]   # CMake; -i for the TUI. Rerun after adding/removing module files
./b build [-j4] [-m]                       # -m regenerates protobuf messages
./b tests run [<substring>] [-V]           # Needs -DBUILD_TESTS=ON
./b run [--gdb] <role> [args]
./b install -t -co -u booster <ROBOT_IP>
./b format [--check]                       # Run before finishing
./b module generate <path> [--director]    # Scaffold a module
./b yarn <script>                          # NUsight2, see nusight2/CLAUDE.md
```

## Architecture

- **Modules** are NUClear reactors in `module/<layer>/<Name>/` (`src/`, `data/config/<Name>.yaml`, `test/`, `README.md`), namespace `module::<layer>`. They communicate only by emitting and reacting to messages.
- **Messages** are protobuf in `shared/message/<layer>/*.proto`, never defined in a module.
- **Roles** (`roles/*.role`) list the modules in a binary, in startup order: core first, hardware IO last.
- **The Director** (`shared/extension/Behaviour.hpp`) runs the behaviour layers. Those modules derive from
  `BehaviourReactor`. Use the `nuclear-director` skill for the DSL.
- **Config** merges `config/<Name>.yaml` → `<platform>/` → `<hostname>/` → robot name → `bin/<role>/`, and
  hot-reloads.
- **Shared code**: helpers go in `shared/utility` (tests in `shared/tests/utility`), DSL words in `shared/extension`.

## Writing code

Keep the cognitive load low.

- Keep code short. Limit nesting with early returns, and use ternaries for simple choices.
- Log with commas, `log<INFO>("Got", x, "from", y)`. Use `fmt::format` only where it is shorter or needs format
  specifiers. Never concatenate with `+` and `std::to_string`.
- Initialise every variable and member, with `{}` if there is no meaningful value.
- Give every declaration in a `.hpp` a `/// @brief`, plus `@param`, `@return` and `@tparam` where they apply.
- Put tuning values and limits in the module's YAML config, not in code, and don't give them defaults in the header.
- Share data between reactions with NUClear (`With`, `Optional`, `Sync`, `Single`), not mutexes.
- Reuse or add to `shared/utility` rather than putting general logic in a module.
- Declare a module's internal types and helpers in its `.hpp`.
- Name transforms and vectors by the maths convention: `Hab` (b to a), `rABb`, `vBb`.
- Naming: `PascalCase` classes, `snake_case` functions, variables and YAML keys, `SCREAMING_SNAKE_CASE` constants.
- Keep comments short. Comments in generic code shouldn't mention particular callers, nor discuss other modules unless important.
- Remove `using` declarations and includes that are no longer used.
- Use Australian/British spelling (colour, behaviour, localisation) in comments, docs, logs, commits and new
  identifiers. Don't rename existing or external identifiers.

## Changing existing code

- Don't change the copyright year in an existing licence header.
- Before deleting a message, field or module, search the whole repo, including `nusight2/` and `roles/`.
- When a `.proto` changes, update `nusight2/` and tests.
- Update the module's `README.md` (Consumes/Emits) when its behaviour changes.
