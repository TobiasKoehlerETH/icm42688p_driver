# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "pyserial>=3.5",
# ]
# ///
"""Measure ICM-42688-P sample rate over UART and convert the most recent
accelerometer readings to milli-g.

Frame layout produced by the firmware:
    [0xAA, 0x55, seq_lo, seq_hi, (ax_lo, ax_hi, ay_lo, ay_hi, az_lo, az_hi) * 50]
    = 304 bytes/frame, 200 frames/s, 10_000 samples/s, 60_800 bytes/s

Run with: uv run host/sample_rate.py --port COM5
"""

import argparse
import struct
import sys
import time
from collections import deque

import serial
import serial.tools.list_ports

SYNC = b"\xAA\x55"
SAMPLES_PER_FRAME = 50
SAMPLE_BYTES = 6
FRAME_PAYLOAD_BYTES = 2 + SAMPLES_PER_FRAME * SAMPLE_BYTES  # seq + samples
FRAME_TOTAL_BYTES = 2 + FRAME_PAYLOAD_BYTES  # sync + payload

# Accel range -> LSB per g (datasheet §3.2)
LSB_PER_G = {
    "gpm2": 16384.0,
    "gpm4": 8192.0,
    "gpm8": 4096.0,
    "gpm16": 2048.0,
}


def list_ports() -> list[serial.tools.list_ports_common.ListPortInfo]:
    return list(serial.tools.list_ports.comports())


def first_serial_port() -> str:
    ports = list_ports()
    if not ports:
        raise SystemExit("no serial ports found")
    return ports[0].device


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--port", default=None,
                   help="serial port (default: first port enumerated)")
    p.add_argument("--list-ports", action="store_true",
                   help="list detected serial ports and exit")
    p.add_argument("--baud", type=int, default=921_600)
    p.add_argument("--fs", choices=LSB_PER_G.keys(), default="gpm16",
                   help="accel full-scale range configured in firmware (default gpm16)")
    p.add_argument("--seconds", type=float, default=5.0,
                   help="measurement window in seconds (default 5)")
    p.add_argument("--show-last", type=int, default=10,
                   help="how many recent samples to print in mg at the end")
    return p.parse_args()


def find_sync(ser: serial.Serial) -> None:
    """Block until SYNC is read; leaves the read cursor just past SYNC.

    If the port stays silent for several seconds we surface a hint —
    otherwise the script appears to hang with no output."""
    state = 0
    bytes_seen = 0
    silence_start = time.perf_counter()
    warned = False
    while True:
        b = ser.read(1)
        if not b:
            if not warned and time.perf_counter() - silence_start > 3.0:
                print(
                    "  [hint] no bytes received in 3 s. wrong COM port? "
                    "ST-Link VCP is NOT the UART — defmt logs travel over SWD. "
                    "Check that --port points at a USB-UART dongle wired to "
                    "MCU PB6 (TX) and GND. Run with --list-ports to see options.",
                    flush=True,
                )
                warned = True
            continue
        bytes_seen += 1
        byte = b[0]
        if state == 0 and byte == 0xAA:
            state = 1
        elif state == 1 and byte == 0x55:
            return
        else:
            state = 1 if byte == 0xAA else 0


def main() -> int:
    args = parse_args()

    if args.list_ports:
        ports = list_ports()
        if not ports:
            print("no serial ports found")
            return 1
        for p in ports:
            print(f"  {p.device}\t{p.description}\t[{p.hwid}]")
        return 0

    lsb_per_g = LSB_PER_G[args.fs]
    port = args.port or first_serial_port()

    print("Detected serial ports:", flush=True)
    for p in list_ports():
        marker = " <- using" if p.device == port else ""
        print(f"  {p.device}\t{p.description}{marker}", flush=True)
    print(f"Opening {port} @ {args.baud} baud, fs={args.fs}, "
          f"window={args.seconds}s", flush=True)

    with serial.Serial(port, args.baud, timeout=1.0) as ser:
        ser.reset_input_buffer()

        # Sync once at start. After that we trust the framing and re-sync
        # only on a payload-shape mismatch.
        find_sync(ser)

        frames_ok = 0
        frames_resync = 0
        seq_gaps = 0
        bytes_read = FRAME_TOTAL_BYTES  # already consumed sync
        prev_seq: int | None = None
        recent_samples: deque[tuple[int, int, int]] = deque(maxlen=max(args.show_last, 1))

        t_start = time.perf_counter()
        t_next_log = t_start + 1.0

        while True:
            now = time.perf_counter()
            if now - t_start >= args.seconds:
                break

            payload = ser.read(FRAME_PAYLOAD_BYTES)
            if len(payload) != FRAME_PAYLOAD_BYTES:
                # Timed out mid-frame; resync.
                find_sync(ser)
                frames_resync += 1
                bytes_read += FRAME_TOTAL_BYTES
                continue
            bytes_read += FRAME_TOTAL_BYTES

            # Peek the next two bytes; if they aren't the sync, the framing
            # slipped (e.g. dropped byte) and we need to resync.
            (seq,) = struct.unpack_from("<H", payload, 0)
            samples_raw = payload[2:]
            # Unpack all 50 samples in one struct call.
            unpacked = struct.unpack(f"<{SAMPLES_PER_FRAME * 3}h", samples_raw)
            for i in range(SAMPLES_PER_FRAME):
                recent_samples.append(unpacked[3 * i:3 * i + 3])

            frames_ok += 1
            if prev_seq is not None:
                expected = (prev_seq + 1) & 0xFFFF
                if seq != expected:
                    seq_gaps += 1
            prev_seq = seq

            # Read the next sync to keep the cursor aligned for the next frame.
            head = ser.read(2)
            if head != SYNC:
                find_sync(ser)
                frames_resync += 1

            if now >= t_next_log:
                elapsed = now - t_start
                samples = frames_ok * SAMPLES_PER_FRAME
                print(
                    f"[{elapsed:5.2f}s] frames={frames_ok:6d} "
                    f"samples={samples:8d} rate={samples/elapsed:8.1f} sa/s "
                    f"resyncs={frames_resync} seq_gaps={seq_gaps}",
                    flush=True,
                )
                t_next_log = now + 1.0

        elapsed = time.perf_counter() - t_start

    samples = frames_ok * SAMPLES_PER_FRAME
    print()
    print(f"=== Result over {elapsed:.3f} s ===")
    print(f"  frames received: {frames_ok}  ({frames_ok/elapsed:.2f} /s)")
    print(f"  samples decoded: {samples}  ({samples/elapsed:.2f} sa/s)")
    print(f"  bytes read:      {bytes_read}  ({bytes_read/elapsed:.0f} B/s)")
    print(f"  sequence gaps:   {seq_gaps}")
    print(f"  resyncs:         {frames_resync}")
    if recent_samples:
        print(f"\nLast {len(recent_samples)} samples in mg (fs={args.fs}, {lsb_per_g:.0f} LSB/g):")
        for ax, ay, az in recent_samples:
            mg = lambda v: v * 1000.0 / lsb_per_g
            print(f"  ax={mg(ax):+9.2f}  ay={mg(ay):+9.2f}  az={mg(az):+9.2f}  mg")

    return 0


if __name__ == "__main__":
    sys.exit(main())
