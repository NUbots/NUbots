---
name: cpp-style
description: Apply NUbots C++20 conventions when writing or reviewing reactors, headers and utilities. Covers names, frame notation, ownership, documentation and formatting.
---

# C++ in NUbots

Use [NUbook conventions](https://nubook.nubots.net/guides/general/code-conventions/),
[.clang-format](../../../.clang-format) and [.clang-tidy](../../../.clang-tidy). Match neighbouring APIs.

- Use `PascalCase` for classes, `snake_case` for functions, variables and YAML keys, and
  `SCREAMING_SNAKE_CASE` for named constants. Keep established mathematical notation.
- `Hab` maps coordinates from frame b into a. `rABb` points from B to A, expressed in b.
  For example `Hfw * rBWw` gives the ball's field position. Rotate a direction without translating it.
  Document units and frames where the value enters a public interface.
- Put the interface and Doxygen comments in the header. Describe assumptions, valid ranges, ownership
  and failure behaviour. Keep implementation details in the source and file-local helpers in an anonymous namespace.
- A reactor and its task can have the same name. A local alias such as `using WalkTask = message::skill::Walk;`
  makes the distinction visible. See [Walk.cpp](../../../module/skill/Walk/src/Walk.cpp).
- Read message inputs by const reference when their lifetime is limited to the callback. Transfer new payloads
  with `std::make_unique` or `std::move`. Avoid capturing references to callback arguments in deferred work.
  Materialise Eigen expressions that would outlive their operands.

## Check the diff

Run `./b format --check --verbose`. The formatter handles include grouping, four-space indentation and
a 120-column limit. Its default file set comes from the diff against `origin/main`, so verify that new
files are included. [CI builds](../../../CMakeLists.txt) can promote warnings to errors.
[Compile the affected target](../build-run/SKILL.md) and exercise the changed path.
