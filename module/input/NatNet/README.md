# NatNet

## Description

Receives OptiTrack NatNet motion-capture packets and converts them into `message::input::MotionCapture`.

The module listens to NatNet data broadcasts, pings the discovered server, requests model definitions, and then parses
frame packets into NUbots mocap messages.

In the Motive software, ensure the advanced streaming settings are set to the following:

#### Motive Streaming Settings

**Broadcast Frame Data:** On
**Local Interface:** <motive_device_ip> # Set to the ip of the device running motive, sometimes toggling on/off needed

#### Marker Options

- **Labeled Markers:** Off
- **Unlabeled Markers:** Off
- **Asset Markers:** Off

#### Rigid Body Options

- **Rigid Bodies:** On
- **Skeletons:** Off
- **Skeleton Coordinates:** Global
- **Skeleton As Rigid Bodies:** Off
- **Bone Naming Convention:** Motive
- **Up Axis:** Z Up

#### Miscellaneous

- **Remote Trigger:** Off
- **Transmission Type:** Multicast
- **Subject Prefix:**
- **Visual3D Compatible:** Off
- **Scale:** 1

#### Networking

- **Command Port:** 1510
- **Data Port:** 1511
- **Multicast Interface:** `239.255.42.99`
- **Multicast as Broadcast:** On
- **Socket Size:** 1000000

## Usage

Install `module::input::NatNet` and configure `NatNet.yaml`.

Default configuration values:

- `command_port: 1510`
- `data_port: 1511`
- `dump_packets: false`
- `max_delay_samples: 100`

At runtime the module:

- Binds UDP sockets for NatNet command and data traffic
- Detects the active NatNet server from incoming broadcast packets
- Retries unanswered pings every two seconds while broadcasts continue
- Returns to discovery after two seconds without data from the selected server
- Requests model definitions when needed
- Estimates and logs network delay statistics

### Troubleshooting

At `INFO`, look for server discovery, the negotiated NatNet version, model definitions and the first frame.
If discovery stalls, check that Motive is broadcasting on the configured data port.
If pings keep timing out, check that Motive can reply to the robot's ephemeral UDP command socket.

Use `DEBUG` for frame rate, dropped frames and mean delay every five seconds while frames arrive.
Use `TRACE` for individual packet types and sizes.

## Consumes

- `extension::Configuration` from `NatNet.yaml`
- `NUClear::UDP::Packet` (NatNet command traffic)
- `NUClear::UDP::Packet` via `UDP::Broadcast` on `data_port` (NatNet frame traffic)

## Emits

- `message::input::MotionCapture`

## Dependencies

- An OptiTrack motion capture system sending packets over the network using the NatNet protocol.
