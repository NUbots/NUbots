#!/usr/bin/env python3
#
# MIT License
#
# Copyright (c) 2026 NUbots
#
# This file is part of the NUbots codebase.
# See https://github.com/NUbots/NUbots for further info.
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
#

import argparse
import os
import re
import shutil
import sys

import b
from utility.dockerise import run_on_docker

workspace_dir = os.path.join(b.project_dir, "tools", "rust")
manifest_path = os.path.join(workspace_dir, "Cargo.toml")
crates_dir = os.path.join(workspace_dir, "crates")


def _find_tools():
    """Every crate under tools/rust/crates with a src/main.rs is a tool; its binary is named after its directory."""
    tools = {}
    if not os.path.isdir(crates_dir):
        return tools

    for name in sorted(os.listdir(crates_dir)):
        cargo_toml = os.path.join(crates_dir, name, "Cargo.toml")
        if os.path.isfile(cargo_toml) and os.path.isfile(os.path.join(crates_dir, name, "src", "main.rs")):
            with open(cargo_toml, "r") as f:
                match = re.search(r'^description\s*=\s*"(.*)"', f.read(), re.MULTILINE)
            tools[name] = match.group(1) if match else ""

    return tools


def _forward_tool_args(names):
    """
    argparse will not hand arguments that start with "-" to a REMAINDER positional, so `./b rust hello --name x`
    would fail with "unrecognised arguments". Put a "--" straight after the tool name so everything after it is
    passed through untouched. b.py parses sys.argv after register() runs, and run_on_docker forwards sys.argv into
    the container, where the "--" is already in place and is not added again.
    """
    if sys.argv[1:2] != ["rust"]:
        return  # b.py also calls register() when building the help for an unknown command

    for i in range(2, len(sys.argv)):
        if sys.argv[i] in names:
            if sys.argv[i + 1 : i + 2] != ["--"]:
                sys.argv.insert(i + 1, "--")
            return


@run_on_docker
def register(command):
    command.description = (
        "Build and run a Rust tool from tools/rust inside the docker container. "
        "Docker options (e.g. --rebuild) go before the tool name, everything after it goes to the tool."
    )

    tools = _find_tools()
    subcommands = command.add_subparsers(dest="rust_tool", metavar="tool", help="The Rust tool to run")
    subcommands.required = True

    # `cargo` is reserved to run cargo itself in the workspace, e.g. `./b rust cargo fmt` or `./b rust cargo test`
    tools = {"cargo": "Run cargo in the tools/rust workspace (e.g. fmt, clippy, test, new crates/<name>)", **tools}

    for name, description in tools.items():
        # add_help=False so that -h/--help reaches the tool's own argument parser
        parser = subcommands.add_parser(name, help=description, add_help=False)
        parser.add_argument("args", nargs=argparse.REMAINDER, help="Arguments passed to the tool")

    _forward_tool_args(tools.keys())


@run_on_docker
def run(rust_tool, args, **kwargs):
    # Drop the "--" added by _forward_tool_args (argparse keeps it in a REMAINDER)
    if args[:1] == ["--"]:
        args = args[1:]

    if shutil.which("cargo") is None:
        print(
            "cargo was not found in the docker image. Rebuild the image to get the Rust toolchain, "
            "e.g. `./b target generic` or pass --rebuild before the tool name.",
            file=sys.stderr,
        )
        sys.exit(1)

    if rust_tool == "cargo":
        os.chdir(workspace_dir)
        cmd = ["cargo", *args]
    else:
        # Keep the caller's cwd so relative paths given to the tool still work.
        # Cargo's status output goes to stderr, so the tool's stdout can still be piped.
        cmd = ["cargo", "run", "--release", "--manifest-path", manifest_path, "--bin", rust_tool, "--", *args]

    os.execvp(cmd[0], cmd)
