#!/usr/bin/env python3
"""fps_probe.py -- measure wolf3d's frame rate on the board.

wolf3d sends one 'F' on the serial port every 16 frames.  This listens for a
while, times them and prints frames per second.  It only reads the port, so
pad_bridge.py can keep sending controller input at the same time.

    sudo python3 27_CPU_GPU/tools/fps_probe.py -p /dev/ttyUSB1 [-t SECONDS]
"""
import argparse
import time

import serial


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("-p", "--port", required=True)
    ap.add_argument("-t", "--time", type=float, default=10.0)
    args = ap.parse_args()

    stamps = []
    with serial.Serial(args.port, 115200, timeout=0.05) as s:
        end = time.time() + args.time
        while time.time() < end:
            for b in s.read(64):
                if b == ord("F"):
                    stamps.append(time.perf_counter())
    if len(stamps) < 2:
        print(f"only {len(stamps)} frame markers in {args.time:.0f} s "
              "(is wolf3d with the probe running?)")
        return 1
    gaps = [b - a for a, b in zip(stamps, stamps[1:])]
    fps = 16 * (len(stamps) - 1) / (stamps[-1] - stamps[0])
    print(f"{fps:.1f} fps average over {stamps[-1] - stamps[0]:.1f} s "
          f"(16-frame groups took {min(gaps) * 1000:.0f}..{max(gaps) * 1000:.0f} ms, "
          f"i.e. {16 / max(gaps):.1f}..{16 / min(gaps):.1f} fps)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
