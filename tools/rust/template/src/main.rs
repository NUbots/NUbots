use anyhow::{ensure, Result};
use clap::Parser;

// The summary shown in `--help` is the `description` in Cargo.toml
#[derive(Parser)]
#[command(version, about)]
struct Args {
    /// A required positional argument
    name: String,

    /// An optional flag with a default value
    #[arg(short, long, default_value_t = 1)]
    count: u32,
}

fn main() -> Result<()> {
    let args = Args::parse();

    // Errors returned from main are printed and exit with a non-zero status
    ensure!(args.count > 0, "--count must be at least 1");

    for _ in 0..args.count {
        println!("Hello, {}!", args.name);
    }

    Ok(())
}
