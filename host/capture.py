#!/usr/bin/env python3
"""Host-side tool to capture Perfetto traces from esp-perfetto-logic over serial.

Usage:
    python capture.py /dev/ttyUSB0 output.perfetto-trace
    python capture.py /dev/ttyUSB0 output.perfetto-trace --duration 10
    python capture.py /dev/ttyUSB0 output.perfetto-trace --baud 921600
"""

import argparse
import sys
import time
import serial


# First byte of a Perfetto Trace.packet field: tag for field 1, wire type 2 (LEN)
TRACE_PACKET_TAG = 0x0A


def find_trace_start(ser):
    """Skip boot log text and find the start of the Perfetto binary stream.

    The Perfetto trace begins with 0x0A (Trace.packet field tag). Boot logs
    are printable ASCII, so we scan for the first 0x0A that is NOT part of
    a newline-terminated text line.
    """
    buf = b""
    while True:
        chunk = ser.read(ser.in_waiting or 1)
        if not chunk:
            continue
        buf += chunk

        # Look for the trace start marker. Boot log lines end with \n (0x0A)
        # but a real Trace.packet tag is followed by a varint length, not
        # printable ASCII.  We look for 0x0A followed by a byte whose high
        # bit may be set (varint continuation) or a small length value that
        # isn't a printable character.
        while len(buf) >= 2:
            idx = buf.find(bytes([TRACE_PACKET_TAG]))
            if idx == -1:
                # Keep last byte in case it's split across reads
                buf = buf[-1:]
                break
            next_byte = buf[idx + 1]
            # A varint length byte: either has continuation bit set, or is a
            # small non-newline value (our packets are typically 10-80 bytes).
            # Newlines (0x0A, 0x0D) and other printable chars (0x20-0x7E)
            # after a real 0x0A newline would be text.  Real protobuf lengths
            # are small numbers (< 0x80 for single-byte varint) that aren't
            # typical line-start chars.  Heuristic: accept if next byte
            # has high bit set OR is in 0x01-0x09, 0x0B-0x0C, 0x0E-0x1F range.
            if next_byte > 0x7F or (0 < next_byte < 0x20 and next_byte not in (0x0A, 0x0D)):
                return buf[idx:]
            # It was just a newline in the boot log, skip past it
            buf = buf[idx + 1:]
        # If buffer getting large with no match, trim old text
        if len(buf) > 4096:
            buf = buf[-256:]


# End-of-stream sentinel: an empty Trace.packet (field 1, LEN, length 0)
END_SENTINEL = bytes([TRACE_PACKET_TAG, 0x00])


def capture(ser, output_path, duration=None):
    """Read Perfetto trace data from serial and write to file."""
    print(f"Waiting for trace data on {ser.port}...")
    leading = find_trace_start(ser)
    print(f"Trace stream found, capturing to {output_path}")

    start = time.monotonic()
    total = len(leading)

    with open(output_path, "wb") as f:
        f.write(leading)
        # Tail of unwritten data used for sentinel detection across chunks
        tail = leading[-len(END_SENTINEL) + 1:] if len(leading) >= 1 else b""

        try:
            while True:
                if duration and (time.monotonic() - start) >= duration:
                    break

                chunk = ser.read(ser.in_waiting or 1)
                if not chunk:
                    continue

                # Check for the end-of-stream sentinel spanning the
                # boundary between the previous chunk and this one, or
                # within this chunk itself.
                combined = tail + chunk
                sentinel_pos = combined.find(END_SENTINEL)
                if sentinel_pos != -1:
                    # Write everything up to (but not including) the sentinel
                    keep = sentinel_pos - len(tail)
                    if keep > 0:
                        f.write(chunk[:keep])
                        total += keep
                    break

                f.write(chunk)
                total += len(chunk)
                tail = combined[-len(END_SENTINEL) + 1:]

                elapsed = time.monotonic() - start
                rate = total / elapsed if elapsed > 0 else 0
                print(
                    f"\r  {total:,} bytes captured "
                    f"({elapsed:.1f}s, {rate:.0f} B/s)   ",
                    end="",
                    flush=True,
                )
        except KeyboardInterrupt:
            pass

    elapsed = time.monotonic() - start
    print(f"\nDone. {total:,} bytes in {elapsed:.1f}s saved to {output_path}")
    print(f"Open with: https://ui.perfetto.dev/")


def main():
    parser = argparse.ArgumentParser(
        description="Capture Perfetto traces from esp-perfetto-logic"
    )
    parser.add_argument("port", help="Serial port (e.g. /dev/ttyUSB0)")
    parser.add_argument("output", help="Output file path (.perfetto-trace)")
    parser.add_argument(
        "--baud", type=int, default=115200, help="Baud rate (default: 115200)"
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=None,
        help="Capture duration in seconds (default: until Ctrl-C)",
    )
    args = parser.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=1)
    except serial.SerialException as e:
        print(f"Error opening {args.port}: {e}", file=sys.stderr)
        sys.exit(1)

    try:
        capture(ser, args.output, args.duration)
    finally:
        ser.close()


if __name__ == "__main__":
    main()
