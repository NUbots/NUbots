---
name: python-style
description: Write or review Python in the NUbots repository, especially ./b subcommands, reusable tools, argument parsing, dependencies and formatting.
---

# Python in NUbots

Check [pyproject.toml](../../../pyproject.toml) and the nearest tool. Support the project's Python range
(3.10 through 3.12). Use `snake_case` for functions and variables and `PascalCase` for classes.

## Adding a command

- [The dispatcher](../../../nuclear/b.py) discovers commands by path. `tools/nbs/filter.py` is `./b nbs filter`.
  Define `register(command)` to add arguments and `run(..., **kwargs)` to receive parsed values.
  Keep parsing and execution separate so `--help` can run without starting the operation.
- Put reusable code in [tools/utility](../../../tools/utility). The dispatcher puts `tools/` on the import
  path and exposes `b.project_dir`. Distinguish repository paths from user paths relative to the invocation.
- Check where the command should run. [build.py](../../../tools/build.py) decorates both entry points with
  `@run_on_docker`. [NBS tools](../../../tools/nbs/__init__.py) register optional dependencies for their group.
  Keep expensive imports local to the commands that need them.
- Check subprocess exit status, pass arguments as a list and propagate failures. For a data export, keep
  progress on stderr so stdout remains machine-readable.

## Verify

Run the subcommand's help and a small example in a temporary directory. Check a failing input and the
exit code. Use [the formatter](../../../tools/format.py) via `./b format --check --verbose`.
For a new file outside the Git diff, run `uv run isort --check-only path/to/file.py` and
`uv run black --check path/to/file.py`. Both use 120 columns. isort groups `b` and `utility` as first-party.
