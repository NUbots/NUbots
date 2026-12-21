# Rust tools

Tools for the codebase written in Rust, run through `./b` like the Python tools so they execute inside the docker
container (the host only needs docker, python and uv).

```sh
./b rust                          # List the available tools
./b rust hello --name K1          # Build (if needed) and run the `hello` tool; everything after the name goes to it
./b rust --rebuild hello          # Docker options such as --rebuild, --mount or --network go *before* the tool name
./b rust cargo fmt                # Run cargo in this workspace (fmt, clippy, test, add, ...)
```

## Adding a tool

Each crate in `crates/` with a `src/main.rs` becomes a tool named after its directory. Copy `crates/hello` as a
starting point and change the crate name and `description` (shown in `./b rust --help`). Crates without a `main.rs`
are libraries that the tools can share.

## How it works

`tools/rust/__init__.py` is an ordinary `./b` tool decorated with `run_on_docker`. On the host it re-runs the same
`./b` command in the container; there it runs `cargo run --release --bin <tool> -- <args>` from your current
directory, so relative paths work as expected.

The toolchain is installed in the docker image (`docker/Dockerfile`). `CARGO_HOME` and `CARGO_TARGET_DIR` point at
the build volume, so downloaded crates and build output persist between runs (and are removed by `--clean`). The first
run of a tool compiles it; later runs only rebuild what changed.
