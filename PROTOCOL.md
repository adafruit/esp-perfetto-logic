# SUMP Protocol Reference & Extensions

## Standard SUMP Protocol

### Short Commands (1 byte)

| Byte   | Name         | Description                                      |
|--------|--------------|--------------------------------------------------|
| `0x00` | Reset        | Reset device. Send 5x when state unknown.        |
| `0x01` | Run          | Arm trigger, begin capture.                      |
| `0x02` | ID           | Returns 4-byte device ID (e.g. "1ALS").          |
| `0x04` | Get Metadata | Returns key-value pairs describing the device.   |
| `0x11` | XON          | Resume transmission (flow control).              |
| `0x13` | XOFF         | Pause transmission (flow control).               |

### Long Commands (5 bytes: command + 4 data bytes, little-endian)

| Byte         | Name                        | Data                                            |
|--------------|-----------------------------|-------------------------------------------------|
| `0x80`       | Set Divider                 | freq = clock / (x + 1)                          |
| `0x81`       | Set Read & Delay Count      | Samples to read + post-trigger depth (each ÷ 4) |
| `0x82`       | Set Flags                   | demux, filter, channel groups, ext clock, invert |
| `0xC0`-`0xCC`| Set Trigger Mask (stage 0-3)| Which bits participate in trigger                |
| `0xC1`-`0xCD`| Set Trigger Values (stage 0-3)| Required bit values for trigger                |
| `0xC2`-`0xCE`| Set Trigger Config (stage 0-3)| delay, level, channel, serial/parallel, start  |

### Set Flags (0x82) Bit Definitions

| Bit(s) | Name                   | Description                                 |
|--------|------------------------|---------------------------------------------|
| 0      | `DEMUX`                | Enable demux input module (filter must be off) |
| 1      | `NOISE_FILTER`         | Enable noise filter (demux must be off)     |
| 2      | `DISABLE_CHANGROUP_1`  | Disable channel group 1 (channels 0-7)      |
| 3      | `DISABLE_CHANGROUP_2`  | Disable channel group 2 (channels 8-15)     |
| 4      | `DISABLE_CHANGROUP_3`  | Disable channel group 3 (channels 16-23)    |
| 5      | `DISABLE_CHANGROUP_4`  | Disable channel group 4 (channels 24-31)    |
| 6      | `CLOCK_EXTERNAL`       | Use external clock source                   |
| 7      | `INVERT_EXT_CLOCK`     | Invert external clock                       |
| 8      | `RLE`                  | Enable run-length encoding                  |
| 9      | `SWAP_CHANNELS`        | Swap channel pairs                          |
| 10     | `EXTERNAL_TEST_MODE`   | External test mode                          |
| 11     | `INTERNAL_TEST_MODE`   | Internal test mode                          |
| 12-13  | Reserved               |                                             |
| 14     | `RLEMODE0`             | RLE mode selector bit 0                     |
| 15     | `RLEMODE1`             | RLE mode selector bit 1                     |

### Run-Length Encoding (RLE)

Enabled by setting bit 8 (`RLE`) in Set Flags (`0x82`). When active, the
**most significant bit** of each sample word becomes an RLE flag instead of
data, so the highest channel in the active sample width is sacrificed.

**Data format:** samples are sent as `<value> <count>` pairs:

- **MSB = 0**: word is a **sample value** (data in remaining bits)
- **MSB = 1**: word is a **repeat count** (clear MSB to get count)

The MSB position depends on the active sample width:
- 8-bit mode (1 channel group): bit 7
- 16-bit mode (2 groups): bit 15
- 32-bit mode (all groups): bit 31

**RLE modes** (selected by bits 15:14 of flags):

| Bits 15:14 | Mode | Count semantics                              |
|------------|------|----------------------------------------------|
| 00         | 0    | Inclusive — count includes the sample itself  |
| 01         | 1    | Exclusive — count is additional repeats (+1 total) |
| 11         | 3    | Exclusive, allows multiple consecutive count words |

Mode 0 is the original/default. sigrok's libsigrok OLS driver implements
**exclusive** count decoding (mode 1 semantics): it expands each pair into
`rle_count + 1` copies of the sample value.

**Known sigrok bug:** sigrok sends the total expected sample count to the
device, but the device interprets it as compressed sample count, so with
RLE active the device may return more data than sigrok expects. The
decoding logic itself is correct, but capture length negotiation is broken.

### Metadata Keys (0x04 Response)

Device sends a sequence of 1-byte keys followed by data. Key format:
upper 3 bits = type (determines data length), lower 5 bits = token.
Sequence ends with key `0x00`. Clients must ignore unknown keys.

| Byte   | Type    | Content                     |
|--------|---------|-----------------------------|
| `0x00` | —       | End of metadata             |
| `0x01` | string  | Device name                 |
| `0x02` | string  | FPGA firmware version       |
| `0x03` | string  | Ancillary firmware version  |
| `0x20` | uint32  | Number of probes            |
| `0x21` | uint32  | Sample memory (bytes)       |
| `0x22` | uint32  | Dynamic memory (bytes)      |
| `0x23` | uint32  | Max sample rate (Hz)        |
| `0x24` | uint32  | Protocol version            |
| `0x40` | uint8   | Number of probes (short)    |
| `0x41` | uint8   | Protocol version (short)    |

String types are null-terminated. uint32 is big-endian.

## Unused Command Space

The following ranges are unused across all known implementations (Bus Pirate,
HydraFW, ESP32 sigrok, RP2040, picoprobe):

- Short: `0x03`, `0x05`-`0x10`, `0x12`, `0x14`-`0x7F`
- Long: `0x83`-`0xBF`

## Proposed Extensions for esp-perfetto-logic

### `0x05` — Set Output Format (short command + 1 byte)

Selects the data format used after `0x01` (Run).

| Value | Format                                              |
|-------|-----------------------------------------------------|
| `0x00`| Standard SUMP (raw samples, newest-first, post-capture) |
| `0x01`| Perfetto (streaming protobuf trace, edge-detected)  |

Default is `0x00` (standard SUMP) so unaware clients work unchanged.

### `0x83` — Set Pin Mapping (long command, 5 bytes)

Maps a logical channel to a physical GPIO.

    0x83  [channel]  [gpio]  [0x00]  [0x00]

- `channel`: logical channel number (0-15)
- `gpio`: GPIO number on the ESP32-P4 (0-54, or 0xFF for unused)

Send one command per channel. Mapping persists until reset.

### `0x84` — Set Enable Pin (long command, 5 bytes)

Configures the input enable/valid pin.

    0x84  [gpio]  [flags]  [0x00]  [0x00]

- `gpio`: GPIO number (0xFF to disable)
- `flags` bit 0: active-low (1 = active-low, 0 = active-high)

### `0x85` — Set Extended Read Count (long command, 5 bytes)

Sets the sample count as a full 32-bit value, overriding the 16-bit
read count from the standard `0x81` command. Allows up to 4,294,967,295
samples.

    0x85  [count_byte0]  [count_byte1]  [count_byte2]  [count_byte3]

- `count`: 32-bit little-endian sample count (0 = unlimited/streaming)

Send after `0x81` if you need more than 262144 samples.

### Custom Metadata Keys (0x04 Response)

| Byte   | Type    | Content                                 |
|--------|---------|-----------------------------------------|
| `0x04` | string  | Output format capabilities ("sump,perfetto") |
| `0x05` | string  | Supported extensions (comma-separated "cmd:name" pairs) |
| `0x25` | uint32  | Max GPIO number                         |
| `0x42` | uint8   | Current output format (0=SUMP, 1=Perfetto) |

## References

- Original SUMP protocol: http://www.sump.org/projects/analyzer/protocol/
- OLS extended protocol: http://dangerousprototypes.com/docs/The_Logic_Sniffer's_extended_SUMP_protocol
- Bus Pirate SUMP: https://docs.buspirate.com/docs/binmode-reference/protocol-sump/
- sigrok OLS wiki: https://sigrok.org/wiki/Openbench_Logic_Sniffer
- libsigrok OLS driver (flag defines): https://github.com/sigrokproject/libsigrok/blob/master/src/hardware/openbench-logic-sniffer/protocol.h
- libsigrok OLS driver (RLE decode): https://github.com/sigrokproject/libsigrok/blob/master/src/hardware/openbench-logic-sniffer/protocol.c
- Logic Sniffer RLE: http://dangerousprototypes.com/docs/Logic_Sniffer_RLE
