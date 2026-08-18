# esp-perfetto-logic

Logic analyzer components for ESP-IDF. Captures digital signals with the PARLIO
peripheral, speaks an extended SUMP protocol for configuration, and returns
Perfetto-encoded traces for viewing and analysis.

## Components

- `logic_capture` — PARLIO capture engine, up to 16 channels
- `perfetto_trace` — encodes captured samples as a Perfetto protobuf trace
- `sump` — SUMP protocol state machine and metadata
- `sump_io` — transport glue for the SUMP layer

`PROTOCOL.md` documents the SUMP commands, including the non-standard extensions
this firmware adds.

## Requirements

- A target with the PARLIO peripheral. This includes the ESP32-P4; it does not
  include the ESP32-S3.
- PSRAM. Captures are buffered rather than streamed, and the buffer is sized
  from the largest free PSRAM block. Without PSRAM the allocation falls back to
  internal SRAM and the buffer collapses to a 16 KB floor.

## Setup

The repository pins ESP-IDF as a submodule:

```bash
git clone --recursive https://github.com/adafruit/esp-perfetto-logic.git
cd esp-perfetto-logic
./esp-idf/install.sh esp32p4
. ./esp-idf/export.sh
```

## Build

The repository root is itself an ESP-IDF project:

```bash
idf.py set-target esp32p4
idf.py build flash monitor
```

Channel count, sample rate and per-channel GPIO are set under
`Logic Capture Configuration` in `idf.py menuconfig`. The defaults are 4
channels at 1 MHz on GPIO 10 through 13.

There is also a standalone example that exposes the analyzer over USB CDC:

```bash
cd examples/usb_cdc
idf.py set-target esp32p4
idf.py build flash monitor
```

## Using it as a component

Add the components you need as git dependencies in your project's
`main/idf_component.yml`:

```yaml
dependencies:
  logic_capture:
    git: https://github.com/adafruit/esp-perfetto-logic.git
    path: components/logic_capture
    version: main
```

`perfetto_trace`, `sump` and `sump_io` are added the same way. Note the
component manager builds every dependency it resolves regardless of Kconfig, so
gate these by target if your project also builds for a part without PARLIO.

## Host tools

`host/` contains Python scripts for driving a capture over a serial port:

```bash
python host/capture.py /dev/ttyUSB0 output.perfetto-trace
python host/capture.py /dev/ttyUSB0 output.perfetto-trace --duration 10
```

`capture_and_validate.py` and `compare_traces.py` are also there for checking
captures against expected output.

Traces can be opened in any Perfetto UI.
