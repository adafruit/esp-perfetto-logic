#!/usr/bin/env python3
"""Compare an ESP perfetto-logic capture to a Saleae Logic 2 binary export.

Decodes NeoPixel frames from both traces and compares them frame-by-frame.

Usage:
    python compare_traces.py capture.perfetto-trace ~/captures/rainbow/digital_12.bin
"""

import argparse
import struct
import sys
import tempfile

from perfetto.trace_processor import TraceProcessor

# WS2812 timing thresholds (nanoseconds)
WS2812_BIT_THRESHOLD_NS = 500
WS2812_MAX_BIT_NS = 2_000
WS2812_RESET_THRESHOLD_NS = 50_000


# ---------------------------------------------------------------------------
# Saleae Logic 2 binary parser
# ---------------------------------------------------------------------------

def parse_saleae_bin(path):
    """Parse a Saleae Logic 2 digital binary export.

    Returns list of (time_s, value) edges.
    """
    with open(path, "rb") as f:
        identifier = f.read(8)
        if identifier != b"<SALEAE>":
            print(f"ERROR: Not a Saleae binary file (got {identifier!r})",
                  file=sys.stderr)
            sys.exit(1)

        version, typ = struct.unpack("<ii", f.read(8))
        if typ != 0:
            print(f"ERROR: Expected digital type (0), got {typ}", file=sys.stderr)
            sys.exit(1)

        initial_state = struct.unpack("<I", f.read(4))[0]
        begin_time, end_time = struct.unpack("<dd", f.read(16))
        num_transitions = struct.unpack("<Q", f.read(8))[0]

        # Read all transition times at once
        raw = f.read(num_transitions * 8)
        transitions = struct.unpack(f"<{num_transitions}d", raw)

    # Build edge list: (time_s, value)
    edges = []
    state = initial_state
    # Initial state at begin_time
    edges.append((begin_time, state))
    for t in transitions:
        state ^= 1
        edges.append((t, state))

    return edges, begin_time, end_time


# ---------------------------------------------------------------------------
# Perfetto trace parser
# ---------------------------------------------------------------------------

def parse_perfetto_trace(path):
    """Parse a perfetto trace and return list of (time_s, value) edges for D0."""
    tp = TraceProcessor(file_path=path)

    result = tp.query("""
        SELECT c.ts, c.value
        FROM counter c
        JOIN counter_track t ON c.track_id = t.id
        WHERE t.name = 'D0'
        ORDER BY c.ts
    """)

    edges = []
    for row in result:
        # Perfetto timestamps are in nanoseconds
        edges.append((row.ts / 1e9, int(row.value)))

    tp.close()
    return edges


# ---------------------------------------------------------------------------
# NeoPixel decoder (shared)
# ---------------------------------------------------------------------------

def decode_neopixel_from_edges(edges):
    """Decode WS2812 NeoPixel frames from a list of (time_s, value) edges.

    Returns list of frames, where each frame is a list of (R, G, B) tuples.
    Also returns frame_times (timestamp of first bit of each frame).
    """
    frames = []
    frame_times = []
    current_bits = []
    frame_start = None

    for i in range(len(edges) - 1):
        t, val = edges[i]
        next_t, next_val = edges[i + 1]
        duration_ns = (next_t - t) * 1e9

        if val == 1:
            if duration_ns > WS2812_MAX_BIT_NS:
                pass  # not a data bit
            else:
                if not current_bits:
                    frame_start = t
                if duration_ns < WS2812_BIT_THRESHOLD_NS:
                    current_bits.append(0)
                else:
                    current_bits.append(1)
        elif val == 0:
            if duration_ns >= WS2812_RESET_THRESHOLD_NS:
                if current_bits:
                    colors = bits_to_colors(current_bits)
                    if colors:
                        frames.append(colors)
                        frame_times.append(frame_start)
                    current_bits = []
                    frame_start = None

    # Remaining bits
    if current_bits:
        colors = bits_to_colors(current_bits)
        if colors:
            frames.append(colors)
            frame_times.append(frame_start)

    return frames, frame_times


def bits_to_colors(bits):
    """Convert bits to (R, G, B) tuples. WS2812: 24 bits/LED, GRB, MSB first."""
    colors = []
    n_leds = len(bits) // 24
    for i in range(n_leds):
        chunk = bits[i * 24:(i + 1) * 24]
        g = 0
        r = 0
        b = 0
        for bit_idx in range(8):
            g = (g << 1) | chunk[bit_idx]
            r = (r << 1) | chunk[8 + bit_idx]
            b = (b << 1) | chunk[16 + bit_idx]
        colors.append((r, g, b))
    return colors


def color_str(colors):
    return " ".join(f"#{r:02X}{g:02X}{b:02X}" for r, g, b in colors)


# ---------------------------------------------------------------------------
# Comparison
# ---------------------------------------------------------------------------

def compare(perfetto_path, saleae_path):
    print(f"Loading Saleae trace: {saleae_path}")
    saleae_edges, begin, end = parse_saleae_bin(saleae_path)
    print(f"  {len(saleae_edges):,} edges, {end - begin:.6f}s")

    print(f"Loading Perfetto trace: {perfetto_path}")
    perfetto_edges = parse_perfetto_trace(perfetto_path)
    print(f"  {len(perfetto_edges):,} edges")

    print(f"\nDecoding Saleae NeoPixel data...")
    saleae_frames, saleae_times = decode_neopixel_from_edges(saleae_edges)
    print(f"  {len(saleae_frames)} frames")

    print(f"Decoding Perfetto NeoPixel data...")
    perfetto_frames, perfetto_times = decode_neopixel_from_edges(perfetto_edges)
    print(f"  {len(perfetto_frames)} frames")

    # Find overlapping frames by matching colors from the Saleae (ground truth)
    # to the perfetto capture. First, find where the perfetto capture starts
    # in the Saleae timeline by matching the first valid perfetto frame.
    print(f"\n{'=' * 60}")
    print(f"Matching frames")
    print(f"{'=' * 60}")

    # Find first perfetto frame with 2 pixels in the saleae data
    match_start = None
    for pi, pf in enumerate(perfetto_frames):
        if len(pf) != 2:
            continue
        for si, sf in enumerate(saleae_frames):
            if sf == pf:
                match_start = (pi, si)
                break
        if match_start:
            break

    if not match_start:
        print("ERROR: Could not find matching frame between traces")
        return False

    pi_start, si_start = match_start
    print(f"First match: perfetto frame {pi_start} = saleae frame {si_start}")
    print(f"  Color: {color_str(perfetto_frames[pi_start])}")

    # Show where each perfetto frame appears in the saleae timeline
    print(f"\n{'=' * 60}")
    print(f"Perfetto frame positions in Saleae data")
    print(f"{'=' * 60}")
    saleae_index = {}
    for si, sf in enumerate(saleae_frames):
        key = tuple(sf)
        if key not in saleae_index:
            saleae_index[key] = si

    for pi, pf in enumerate(perfetto_frames):
        key = tuple(pf)
        si = saleae_index.get(key)
        marker = ""
        if si is not None and pi > 0:
            prev_key = tuple(perfetto_frames[pi - 1])
            prev_si = saleae_index.get(prev_key)
            if prev_si is not None:
                delta = si - prev_si
                if delta != 1:
                    marker = f"  <-- jump {delta:+d}"
        pixels = len(pf)
        if si is not None:
            print(f"  P{pi:3d} -> S{si:3d}  {color_str(pf)}{marker}")
        else:
            print(f"  P{pi:3d} -> ???   {color_str(pf)}  <-- NOT FOUND{' (' + str(pixels) + ' pixels)' if pixels != 2 else ''}")

    # Compare frame by frame from the match point
    print(f"\n{'=' * 60}")
    print(f"Frame-by-frame comparison")
    print(f"{'=' * 60}")

    mismatches = 0
    missing = 0
    extra_bits = 0
    compared = 0
    si = si_start
    pi = pi_start

    while pi < len(perfetto_frames) and si < len(saleae_frames):
        pf = perfetto_frames[pi]
        sf = saleae_frames[si]

        if pf == sf:
            compared += 1
            pi += 1
            si += 1
            continue

        # Mismatch — try to figure out what happened
        # Check if perfetto frame has wrong pixel count (dropped bits)
        if len(pf) != 2:
            extra_bits += 1
            if extra_bits <= 10:
                print(f"  Perfetto frame {pi}: {len(pf)} pixels "
                      f"(expected {color_str(sf)})")
            pi += 1
            si += 1
            continue

        # Check if perfetto frame matches a later saleae frame (skipped frame)
        found_ahead = False
        for look in range(1, min(5, len(saleae_frames) - si)):
            if pf == saleae_frames[si + look]:
                missing += look
                if missing <= 20:
                    for skip in range(look):
                        print(f"  MISSING: saleae frame {si + skip}: "
                              f"{color_str(saleae_frames[si + skip])}")
                si += look
                found_ahead = True
                break

        if found_ahead:
            continue

        # Check if saleae frame matches a later perfetto frame (extra frame)
        found_ahead = False
        for look in range(1, min(5, len(perfetto_frames) - pi)):
            if sf == perfetto_frames[pi + look]:
                if mismatches < 10:
                    for skip in range(look):
                        print(f"  EXTRA perfetto frame {pi + skip}: "
                              f"{color_str(perfetto_frames[pi + skip])}")
                pi += look
                found_ahead = True
                break

        if found_ahead:
            continue

        # True mismatch
        mismatches += 1
        if mismatches <= 10:
            print(f"  MISMATCH frame {pi}: "
                  f"perfetto={color_str(pf)} "
                  f"saleae={color_str(sf)}")
        pi += 1
        si += 1

    print(f"\n{'=' * 60}")
    print(f"Summary")
    print(f"{'=' * 60}")
    print(f"Saleae frames:   {len(saleae_frames)}")
    print(f"Perfetto frames: {len(perfetto_frames)}")
    print(f"Matched:         {compared}")
    print(f"Mismatches:      {mismatches}")
    print(f"Bad pixel count: {extra_bits}")
    print(f"Missing frames:  {missing}")

    ok = mismatches == 0 and extra_bits == 0 and missing == 0
    if ok:
        print(f"\n** PASS: All frames match")
    else:
        total_errors = mismatches + extra_bits + missing
        print(f"\n** FAIL: {total_errors} error(s)")

    return ok


def main():
    parser = argparse.ArgumentParser(
        description="Compare ESP perfetto-logic capture to Saleae binary export"
    )
    parser.add_argument("perfetto", help="Perfetto trace file (.perfetto-trace)")
    parser.add_argument("saleae", help="Saleae Logic 2 digital binary export (.bin)")
    args = parser.parse_args()

    ok = compare(args.perfetto, args.saleae)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
