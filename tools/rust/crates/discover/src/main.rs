use anyhow::Result;
use clap::Parser;
use std::net::{IpAddr, UdpSocket};
use std::time::{Duration, Instant};
use std::collections::HashMap;
use prost::Message;

const BOOSTER_PORT: u16 = 9000;   // this is what Booster streams their info out at
const SAMPLING_DURATION: u64 = 2; // how long we sample the broadcast packets for


/// One line on what `info` does (shown in `--help`)
#[derive(Parser)]
#[command(version, about)]
struct Args {}

#[derive(Clone, PartialEq, prost::Message)]
struct BoosterInfo {
    #[prost(string, tag = "2")]
    model: String,
    #[prost(string, tag = "3")]
    firmware: String,
    #[prost(string, tag = "6")]
    ip: String,
    #[prost(string, tag = "12")]
    name: String,
    #[prost(uint32, tag = "10")]
    battery: u32,
}

fn main() -> Result<()> {
  let _args: Args = Args::parse();

  let socket = UdpSocket::bind(("0.0.0.0", BOOSTER_PORT))?;

  socket.set_broadcast(true)?;
  socket.set_read_timeout(Some(Duration::from_millis(200)))?;

  let mut buffer = [0u8; 1500];

  // let's get 2 seconds of data to have a look

  let start: Instant = Instant::now(); // now
  let duration = Duration::from_secs(SAMPLING_DURATION);

  let mut found_hosts: HashMap<IpAddr, BoosterInfo> = HashMap::new();

  while start.elapsed() < duration {
    let Ok((amt, src)) = socket.recv_from(&mut buffer) else { continue };
    let data = &buffer[..amt];

    let found_host: BoosterInfo = BoosterInfo::decode(data)?;
    found_hosts.insert(src.ip(), found_host);
  }

  if found_hosts.is_empty() {
    println!("No robots have been found. Make sure you're on the same network, and that the robots are powered on.");
  } else {
    for (host, info) in &found_hosts {
        println!("{} is at {}, its battery is {}%", info.name, host, info.battery);
    }
  }

  Ok(())
}
