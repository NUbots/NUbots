---
name: cpp-style
description: Apply NUbots C++20 conventions when writing or reviewing reactors, headers and utilities. Covers naming, configuration, Eigen frame notation, documentation, ownership and formatting.
---

# C++ in NUbots

## Name things consistently

Use Australian English in new names, comments and log messages. Preserve existing API names and spelling.

| Use                                          | Convention             | Example                    |
| -------------------------------------------- | ---------------------- | -------------------------- |
| Classes, structs and type aliases            | `PascalCase`           | `PlanWalkPath`, `WalkTask` |
| Functions and methods                        | `snake_case`           | `ball_in_own_half()`       |
| Variables, parameters, members and YAML keys | `snake_case`           | `max_velocity`             |
| Named constants                              | `SCREAMING_SNAKE_CASE` | `JOINT_COUNT`              |

A local `const` result still uses the ordinary variable convention. Keep the mathematical notation below
even when the surrounding names use `snake_case`.

## Read and write frame notation

Uppercase letters identify points or origins. Lowercase letters identify coordinate frames.
For example, `B` is the ball, `W` the world origin and `f` the field frame.

- `Hab` transforms points from b to a. `Rab` rotates components from b into a.
  Compose right to left, as in `Hac = Hab * Hbc`. Inversion swaps the labels, as in `Hba = Hab.inverse()`.
- `rABb` is A's position relative to B, expressed in b. `uABb` is the unit direction from B to A in b.
  Check for zero length before normalising. `sABb` denotes spherical coordinates.
- `vAb` and `aAb` are A's velocity and acceleration in b. `vABb` and `aABb` denote the components
  of B's velocity and acceleration towards A in b.

Use a full transform for a position measured from the source frame's origin, e.g. `rBFf = Hfw * rBWw`.
For a displacement between two points, direction, velocity or acceleration, use only the rotation to
change basis. For example, `Rfw * uBCw` gives `uBCf`. Translation would corrupt a direction.

## Document the interface

In the `.hpp`, document classes, structs, functions, methods and member or global variables. Prefer Doxygen
`@` directives. Use `/// @brief` for a short declaration and `/** ... */` for a longer contract.

- Start with `@brief` or a short opening sentence. Use `@details` for context and `@pre` or `@post` for
  conditions callers rely on.
- Match `@param` names to the signature. Describe units, coordinate frames, valid ranges and ownership where
  relevant. Use `@param[in]` or `@param[out]` when direction needs clarifying. Document template parameters with `@tparam`.
- Use `@return` for a result or `@retval` for distinct outcomes. Document exceptions with `@throws`.
  Use `@see` for related declarations and `@warning` for a specific hazard. Use `@copydoc` when two
  declarations share a contract. Wrap examples in `@code{.cpp}` and `@endcode`.

This example follows the [Goalie decision](../../../module/purpose/Goalie/src/Goalie.cpp). Field x increases
towards our own goal. The equality matters when the ball is on the halfway line.

```cpp
#include <Eigen/Geometry>

/**
 * @brief Decide whether the keeper should treat the ball as being in our half.
 * @pre Both inputs contain finite values.
 * @param Hfw Transform from world coordinates to field coordinates.
 * @param rBWw Ball position relative to the world origin, in metres.
 * @retval true The ball is on the halfway line or in our half.
 * @retval false The ball is in the opponent's half.
 */
[[nodiscard]] inline bool ball_in_own_half(const Eigen::Isometry3d& Hfw, const Eigen::Vector3d& rBWw) {
    const Eigen::Vector3d rBFf = Hfw * rBWw;
    return rBFf.x() >= 0.0;
}
```

## Keep tuning values in YAML

- Put thresholds, gains, timeouts and other tunable values in `data/config/<Module>.yaml` with their units.
  Reserve C++ constants for invariants such as the number of joints in a fixed packet format.
- Value-initialise `Config` members with `{}`. Load required settings in `on<Configuration>` with `.as<T>()`.
  Keep the operational default in YAML only. Avoid duplicating it in a member initialiser or `.as<T>(fallback)`.
  Wait for the first successful load before running reactions that depend on these values.

For example, [StrategiseLook.yaml](../../../module/strategy/StrategiseLook/data/config/StrategiseLook.yaml)
sets `ball_search_timeout` in seconds. The [header](../../../module/strategy/StrategiseLook/src/StrategiseLook.hpp)
declares `NUClear::clock::duration ball_search_timeout{};` and the
[configuration callback](../../../module/strategy/StrategiseLook/src/StrategiseLook.cpp) converts seconds to a duration.

## Organise the implementation

- Keep declarations in headers and implementation details in the `.cpp`. Put file-local helpers in an
  anonymous namespace. Match the module path, e.g. `module/skill/Walk` uses `namespace module::skill`.
- Include the matching header first in a `.cpp`. Group system headers, other local headers, then
  `extension/`, `message/` and `utility/`. Use a local alias when a reactor and message share a name,
  e.g. `using WalkTask = message::skill::Walk;` in [Walk.cpp](../../../module/skill/Walk/src/Walk.cpp).
- Read callback inputs by const reference. For deferred work, retain owned data instead of references to
  callback arguments. Create outgoing messages with `std::make_unique` and move named pointers into `emit`.
- Store an Eigen result in a concrete type, as above, or evaluate the expression before its operands expire.

## Check the diff

Indent with four spaces and keep lines within 120 columns. Attach `*` and `&` to the type (`T*`, `const T&`).
Place opening braces on the declaration or control line. Put `else` and `catch` on a new line.
Run `./b format --check --verbose`. The default check uses the diff against `origin/main`, so check that
new files are included. [Build the affected target](../build-run/SKILL.md) and exercise the changed path.

Sources include NUbook's [code conventions](https://nubook.nubots.net/guides/general/code-conventions/)
and [mathematics](https://nubook.nubots.net/system/foundations/mathematics/), the repo's
[.clang-format](../../../.clang-format), [.clang-tidy](../../../.clang-tidy) and [Doxygen configuration](../../../.Doxyfile).
