# Rust tools

Tools for the codebase written in Rust, run through `./b` like the Python tools so they execute inside the docker
container (the host only needs docker, python and uv).

```sh
./b rust                          # List the available tools
./b discover                      # Build (if needed) and run the `discover` tool; everything after the name goes to it
./b rust discover                 # The long form, needed if a Python tool has the same name
./b rust --rebuild discover       # Docker options such as --rebuild, --mount or --network go *before* the tool name
./b rust cargo fmt                # Run cargo in this workspace (fmt, clippy, test, add, ...)
```

## Adding a tool

Copy the template, which has argument parsing and error handling set up:

```sh
cp -r tools/rust/template tools/rust/crates/my_tool
```

Then set `name` (the same as the directory) and `description` (shown in `./b rust --help`) in its `Cargo.toml`, and run
it with `./b my_tool`.

Each crate in `crates/` with a `src/main.rs` becomes a tool named after its directory. Crates without a `main.rs` are
libraries that the tools can share.

## How it works

`tools/rust/__init__.py` is an ordinary `./b` tool decorated with `run_on_docker`. On the host it re-runs the same
`./b` command in the container; there it runs `cargo run --release --bin <tool> -- <args>` from your current
directory, so relative paths work as expected.

The toolchain is installed in the docker image (`docker/Dockerfile`). `CARGO_HOME` and `CARGO_TARGET_DIR` point at
the build volume, so downloaded crates and build output persist between runs (and are removed by `--clean`). The first
run of a tool compiles it; later runs only rebuild what changed.
