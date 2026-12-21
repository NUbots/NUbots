//! Example `./b rust` tool. Copy this crate to start a new tool.

use std::path::Path;

use anyhow::Result;
use clap::Parser;

/// Say hello and show the environment the tool runs in
#[derive(Parser)]
#[command(version, about)]
struct Args {
    /// Who to greet
    #[arg(short, long, default_value = "robot")]
    name: String,

    /// Any extra arguments, echoed back to show they are passed through
    extra: Vec<String>,
}

fn main() -> Result<()> {
    let args = Args::parse();

    println!("Hello, {}!", args.name);
    println!("in docker:   {}", Path::new("/.dockerenv").exists());
    println!("cwd:         {}", std::env::current_dir()?.display());
    println!("hostname:    {}", std::fs::read_to_string("/etc/hostname")?.trim());
    println!("extra args:  {:?}", args.extra);
    Ok(())
}
