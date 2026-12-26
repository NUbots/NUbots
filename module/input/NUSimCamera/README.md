# NUSimCamera

## Description

Reads the camera image out of the shared-memory segment written by **NUSim** (the
MuJoCo simulator's `Camera` module / `SharedImageWriter`) and emits it as
`message::input::Image`. NUSimCamera reads NUSim's VERSION 2 **lock-free seqlock** layout.

The optional eight bytes after the pixels encode the scene capture time as a signed
64-bit Unix timestamp in nanoseconds. The reader uses that time for both the image
and the nearest buffered camera pose. It falls back to receive time for older writers,
invalid timestamps or clock skew over `max_clock_skew`.

Use this module in `roles/nusim/*` only.

## Usage

`data/config/NUSimCamera.yaml` lists, under `cameras`:

- `segment`: name of the [Boost](https://www.boost.org/) shared-memory segment NUSim writes. In a match, NUSim gives
  each robot its own in `NUSIM_CAMERA`.
- `id`: camera ID to differentiate between images
- `name`: name of the camera, used to differentiate between outputs

It also sets how the reader behaves:

- `reconnect_delay`: seconds to wait before reopening a segment that is missing or has the wrong layout
- `stall_timeout`: seconds without a new frame before the reader reconnects
- `poll_interval`: seconds between checks of the segment for a new frame
- `max_image_bytes`: largest image, in bytes, that the reader will copy
- `max_clock_skew`: seconds a capture timestamp may differ from our clock before the receive time is used instead
- `hcw_history`: seconds of camera pose history kept for matching against image timestamps

Reloading the file stops the existing camera threads and starts new ones with the new settings.

The reader maps each segment read-only and never writes to it.

## Emits

- `message::input::Image`

## Dependencies

- [Boost](https://www.boost.org/)
- NUSim writing the camera shared-memory segment (`SharedImageWriter`, VERSION 2 seqlock)
