# ImageCompressor

## Description

Compresses images into JPEG format of specified quality using `TurboJPEG`.
It keeps a configurable number of concurrent compressors per camera and uses the first free one to compress each image.
In the event that no compressors are currently free it will drop the image.

## Usage

Triggers on `message::input::Image`
Configuration from `ImageCompressor.yaml`

## Emits

- `message::output::CompressedImage`

## Dependencies

- TurboJPEG
