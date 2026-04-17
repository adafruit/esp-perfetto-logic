#!/usr/bin/env python3
"""Capture 2 seconds of NeoPixel data on GPIO27 at 80 MHz and validate.

Decodes WS2812 NeoPixel protocol from logic capture, extracts colors,
and checks for repeated consecutive colors (which indicate data corruption).

Usage:
    python capture_and_validate.py /dev/ttyUSB0
    python capture_and_validate.py /dev/ttyUSB0 --baud 921600
"""

import argparse
import struct
import sys
import time
import tempfile

import serial
from perfetto.trace_processor import TraceProcessor

# SUMP protocol commands
CMD_RESET = 0x00
CMD_RUN = 0x01
CMD_ID = 0x02
CMD_METADATA = 0x04
CMD_SET_FORMAT = 0x05
CMD_SET_DIVIDER = 0x80
CMD_SET_PIN_MAP = 0x83
CMD_SET_READ_COUNT_EXT = 0x85

TRACE_PACKET_TAG = 0x0A
END_SENTINEL = bytes([TRACE_PACKET_TAG, 0x00])

SAMPLE_RATE_HZ = 80_000_000
DURATION_S = 2
GPIO_PIN = 27
TOTAL_SAMPLES = SAMPLE_RATE_HZ * DURATION_S

# WS2812 timing thresholds (in nanoseconds)
# T0H: 220-380ns, T1H: 580-1000ns, T0L: 580-1000ns, T1L: 220-420ns
# Bit period ~1.25us. Reset: >280us low.
# We distinguish 0 vs 1 by the high-pulse duration:
#   < 500ns high = 0 bit
#   >= 500ns high = 1 bit
#   > 2us high = not a data bit (too long, part of reset/latch)
WS2812_BIT_THRESHOLD_NS = 500
WS2812_MAX_BIT_NS = 2_000  # high pulses longer than this aren't data bits
WS2812_RESET_THRESHOLD_NS = 50_000  # 50us low = reset/latch


def send_long_cmd(ser, cmd, value):
    ser.write(bytes([cmd]) + struct.pack("<I", value))


def send_short_cmd(ser, cmd):
    ser.write(bytes([cmd]))


def reset_device(ser):
    for _ in range(5):
        send_short_cmd(ser, CMD_RESET)
    time.sleep(0.1)
    ser.reset_input_buffer()


def read_id(ser):
    send_short_cmd(ser, CMD_ID)
    resp = ser.read(4)
    if len(resp) != 4:
        print(f"ERROR: Expected 4-byte ID, got {len(resp)} bytes", file=sys.stderr)
        sys.exit(1)
    return resp.decode("ascii", errors="replace")


def skip_metadata(ser):
    while True:
        key = ser.read(1)
        if not key or key == b"\x00":
            break
        key_val = key[0]
        if key_val & 0x80:
            while True:
                ch = ser.read(1)
                if not ch or ch == b"\x00":
                    break
        elif key_val & 0x40:
            ser.read(1)
        elif key_val & 0x20:
            ser.read(4)
        else:
            break


def find_trace_start(ser):
    buf = b""
    while True:
        chunk = ser.read(ser.in_waiting or 1)
        if not chunk:
            continue
        buf += chunk
        while len(buf) >= 2:
            idx = buf.find(bytes([TRACE_PACKET_TAG]))
            if idx == -1:
                buf = buf[-1:]
                break
            if idx + 1 >= len(buf):
                buf = buf[idx:]
                break
            next_byte = buf[idx + 1]
            if next_byte > 0x7F or (0 < next_byte < 0x20 and next_byte not in (0x0A, 0x0D)):
                return buf[idx:]
            buf = buf[idx + 1:]
        if len(buf) > 4096:
            buf = buf[-256:]


def configure_and_run(ser):
    # Disable all channels
    for ch in range(16):
        send_long_cmd(ser, CMD_SET_PIN_MAP, ch | (0xFF << 8))

    # Map channel 0 to GPIO27
    send_long_cmd(ser, CMD_SET_PIN_MAP, 0 | (GPIO_PIN << 8))

    # Divider 0 = max sample rate (80 MHz from USB example)
    send_long_cmd(ser, CMD_SET_DIVIDER, 0)

    # Extended read count
    send_long_cmd(ser, CMD_SET_READ_COUNT_EXT, TOTAL_SAMPLES)

    # Perfetto output format
    ser.write(bytes([CMD_SET_FORMAT, 0x01]))

    # Run
    send_short_cmd(ser, CMD_RUN)


def capture_perfetto(ser):
    print(f"Waiting for trace data on {ser.port}...")
    leading = find_trace_start(ser)
    print(f"Trace stream found, capturing...")

    start = time.monotonic()
    total = len(leading)
    chunks = [leading]
    tail = leading[-1:] if leading else b""

    try:
        while True:
            chunk = ser.read(ser.in_waiting or 1)
            if not chunk:
                continue

            combined = tail + chunk
            sentinel_pos = combined.find(END_SENTINEL)
            if sentinel_pos != -1:
                keep = sentinel_pos - len(tail)
                if keep > 0:
                    chunks.append(chunk[:keep])
                    total += keep
                break

            chunks.append(chunk)
            total += len(chunk)
            tail = combined[-1:]

            elapsed = time.monotonic() - start
            if elapsed > 0:
                print(
                    f"\r  {total:,} bytes ({elapsed:.1f}s, "
                    f"{total / elapsed:.0f} B/s)   ",
                    end="", flush=True,
                )
    except KeyboardInterrupt:
        pass

    elapsed = time.monotonic() - start
    print(f"\nCapture complete: {total:,} bytes in {elapsed:.1f}s")
    return b"".join(chunks)


def decode_neopixel(events):
    """Decode WS2812 NeoPixel data from counter events.

    Each event has .ts (nanoseconds) and .value (0 or 1).
    NeoPixel protocol: data is encoded in the duration of high pulses.
    - Short high pulse (<500ns) = 0 bit
    - Long high pulse (>=500ns) = 1 bit
    - Long low (>50us) = reset/latch (end of frame)
    - Bit order: MSB first, 24 bits per LED (GRB)
    """
    # Build list of (timestamp_ns, value) edges, filtering out
    # consecutive same-value events (initial state + emit_end repeats)
    # and glitch pulses shorter than the minimum valid NeoPixel pulse.
    MIN_PULSE_NS = 100  # pulses shorter than this are glitches

    raw_edges = [(e.ts, int(e.value)) for e in events]

    # Merge consecutive same-value events (keep the first)
    edges = [raw_edges[0]]
    for i in range(1, len(raw_edges)):
        if raw_edges[i][1] != edges[-1][1]:
            edges.append(raw_edges[i])

    # Filter glitches: if a pulse is shorter than MIN_PULSE_NS,
    # remove both it and the following edge (merging with the
    # surrounding pulse of the same polarity).
    filtered = True
    while filtered:
        filtered = False
        new_edges = []
        i = 0
        while i < len(edges):
            if i + 1 < len(edges):
                duration = edges[i + 1][0] - edges[i][0]
                if duration < MIN_PULSE_NS:
                    # Skip this edge and the next (remove the glitch pulse)
                    i += 2
                    filtered = True
                    continue
            new_edges.append(edges[i])
            i += 1
        edges = new_edges

    frames = []  # list of lists of (R, G, B) tuples
    current_bits = []

    for i in range(len(edges) - 1):
        ts, val = edges[i]
        next_ts, next_val = edges[i + 1]
        duration_ns = next_ts - ts

        if val == 1:
            # High pulse — determine bit value (ignore if too long)
            if duration_ns > WS2812_MAX_BIT_NS:
                pass  # not a data bit, part of reset/latch sequence
            elif duration_ns < WS2812_BIT_THRESHOLD_NS:
                current_bits.append(0)
            else:
                current_bits.append(1)
        elif val == 0:
            # Low pulse — check for reset
            if duration_ns >= WS2812_RESET_THRESHOLD_NS:
                # Latch — convert accumulated bits to colors
                if current_bits:
                    colors = bits_to_colors(current_bits)
                    if colors:
                        frames.append(colors)
                    current_bits = []

    # Handle any remaining bits
    if current_bits:
        colors = bits_to_colors(current_bits)
        if colors:
            frames.append(colors)

    return frames


def bits_to_colors(bits):
    """Convert a list of bits to a list of (R, G, B) tuples.

    WS2812 sends 24 bits per LED in GRB order, MSB first.
    """
    colors = []
    # Truncate to multiple of 24
    n_leds = len(bits) // 24
    for i in range(n_leds):
        chunk = bits[i * 24:(i + 1) * 24]
        # GRB order
        g = 0
        r = 0
        b = 0
        for bit_idx in range(8):
            g = (g << 1) | chunk[bit_idx]
            r = (r << 1) | chunk[8 + bit_idx]
            b = (b << 1) | chunk[16 + bit_idx]
        colors.append((r, g, b))

    leftover = len(bits) % 24
    if leftover:
        print(f"  Warning: {leftover} leftover bits (not a multiple of 24)")

    return colors


def validate(trace_data):
    print(f"\n{'=' * 60}")
    print(f"Validating trace ({len(trace_data):,} bytes)")
    print(f"{'=' * 60}")

    trace_path = "capture.perfetto-trace"
    with open(trace_path, "wb") as f:
        f.write(trace_data)
    print(f"Trace saved to {trace_path}")

    tp = TraceProcessor(file_path=trace_path)

    result = tp.query("""
        SELECT
            t.name AS track_name,
            c.ts,
            c.value
        FROM counter c
        JOIN counter_track t ON c.track_id = t.id
        WHERE t.name = 'D0'
        ORDER BY c.ts
    """)

    events = list(result)
    if not events:
        print("ERROR: No counter events found for track D0")
        tp.close()
        return False

    ts_first = events[0].ts
    ts_last = events[-1].ts
    duration_ns = ts_last - ts_first
    duration_s = duration_ns / 1e9
    print(f"Track D0 events: {len(events):,}")
    print(f"Time span: {duration_s:.6f} s")
    print(f"Transitions: {len(events):,}")

    # Decode NeoPixel frames
    print(f"\n{'=' * 60}")
    print(f"Decoding NeoPixel (WS2812) data")
    print(f"{'=' * 60}")

    frames = decode_neopixel(events)
    print(f"\nFrames decoded: {len(frames)}")

    if not frames:
        print("ERROR: No NeoPixel frames found")
        tp.close()
        return False

    ok = True

    # Show frame details
    total_leds = sum(len(f) for f in frames)
    print(f"Total LED updates: {total_leds}")
    leds_per_frame = [len(f) for f in frames]
    if leds_per_frame:
        print(f"LEDs per frame: min={min(leds_per_frame)}, "
              f"max={max(leds_per_frame)}, "
              f"typical={max(set(leds_per_frame), key=leds_per_frame.count)}")

    # Print first few frames
    print(f"\nFirst 10 frames:")
    for i, colors in enumerate(frames[:10]):
        color_strs = [f"#{r:02X}{g:02X}{b:02X}" for r, g, b in colors]
        print(f"  Frame {i}: {' '.join(color_strs)}")

    # Check frame sizes (each should have exactly 2 pixels)
    print(f"\n{'=' * 60}")
    print(f"Checking frame sizes (expect 2 pixels each)")
    print(f"{'=' * 60}")

    bad_frames = 0
    for i, colors in enumerate(frames):
        if len(colors) != 2:
            bad_frames += 1
            if bad_frames <= 10:
                print(f"  Frame {i}: {len(colors)} pixels (expected 2)")
    if bad_frames > 10:
        print(f"  ... and {bad_frames - 10} more bad frames")

    if bad_frames:
        print(f"** FAIL: {bad_frames} frame(s) with wrong pixel count")
        ok = False
    else:
        print(f"All {len(frames)} frames have 2 pixels (OK)")

    # Check for repeated consecutive colors
    print(f"\n{'=' * 60}")
    print(f"Checking for repeated consecutive colors")
    print(f"{'=' * 60}")

    repeated = 0
    for i in range(1, len(frames)):
        if frames[i] == frames[i - 1]:
            repeated += 1
            if repeated <= 10:
                color_strs = [f"#{r:02X}{g:02X}{b:02X}" for r, g, b in frames[i]]
                print(f"  REPEAT at frame {i}: {' '.join(color_strs)}")

    if repeated > 10:
        print(f"  ... and {repeated - 10} more repeats")

    if repeated:
        print(f"\n** FAIL: {repeated} repeated consecutive frame(s) "
              f"out of {len(frames)} total")
        ok = False
    else:
        print(f"\n** PASS: All {len(frames)} frames have unique colors (colorwheel OK)")

    tp.close()
    return ok


def main():
    parser = argparse.ArgumentParser(
        description="Capture NeoPixel data on GPIO27 at 80 MHz and validate colorwheel"
    )
    parser.add_argument("port", help="Serial port (e.g. /dev/ttyUSB0)")
    parser.add_argument(
        "--baud", type=int, default=115200, help="Baud rate (default: 115200)"
    )
    args = parser.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=1)
    except serial.SerialException as e:
        print(f"Error opening {args.port}: {e}", file=sys.stderr)
        sys.exit(1)

    try:
        reset_device(ser)

        device_id = read_id(ser)
        print(f"Device ID: {device_id}")
        if device_id != "1ALS":
            print(f"ERROR: unexpected device ID", file=sys.stderr)
            sys.exit(1)

        send_short_cmd(ser, CMD_METADATA)
        skip_metadata(ser)

        configure_and_run(ser)
        trace_data = capture_perfetto(ser)
        ok = validate(trace_data)
        sys.exit(0 if ok else 1)

    finally:
        ser.close()


if __name__ == "__main__":
    main()
