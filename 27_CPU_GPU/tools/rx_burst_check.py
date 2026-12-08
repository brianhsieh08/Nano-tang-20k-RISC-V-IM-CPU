#!/usr/bin/env python3
"""rx_burst_check.py -- load uart_rx_burst_test and check the receive queue on the board.

    python3 27_CPU_GPU/tools/rx_burst_check.py -p /dev/ttyUSB1

Loads software/tests/uart_rx_burst_test/uart_rx_burst_test.hex with the normal
loader protocol, then for each burst size waits for the board's "READY", sends
that many pattern bytes back to back and reads the board's report line.
Exit status 0 only if every burst came back complete and in order.

The board must be freshly reset (the loader accepts one image per reset).
Requires pyserial.
"""
import argparse
import re
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import send_program as sp  # noqa: E402

HEX = Path(__file__).resolve().parent.parent / "software/tests/uart_rx_burst_test/uart_rx_burst_test.hex"


_pending = bytearray()


def read_until(ser, token, timeout):
    """Return everything up to and including token; keep what follows for the next call."""
    end = time.time() + timeout
    while token not in _pending:
        if time.time() > end:
            raise SystemExit(f"timeout waiting for {token!r}; got {bytes(_pending[-200:])!r}")
        _pending.extend(ser.read(256))
    cut = _pending.index(token) + len(token)
    out = bytes(_pending[:cut])
    del _pending[:cut]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("-p", "--port", required=True)
    ap.add_argument("sizes", nargs="*", type=int, default=[1, 400, 1, 512, 700],
                    help="burst sizes to try (default: 1 400 1 512 700)")
    args = ap.parse_args()

    import serial
    frame = sp.build_frame(sp.load_image(HEX), sp.APP_BASE)
    ok = True
    with serial.Serial(args.port, 115200, timeout=0.05, write_timeout=10) as ser:
        ser.reset_input_buffer()
        ser.write(frame)
        read_until(ser, b"=== uart_rx_burst_test ===", 15)
        print("program loaded and running")
        for n in args.sizes:
            read_until(ser, b"READY\n", 10)
            ser.write(bytes((3 + 7 * i) & 0xFF for i in range(n)))
            line = read_until(ser, b"overrun=", 15) + read_until(ser, b"\n", 5)
            m = re.search(rb"got=(\d+) bad=(\d+) peak=(\d+) overrun=(\d)", line)
            if not m:
                raise SystemExit(f"unparseable report: {bytes(line)!r}")
            got, bad, peak, overrun = (int(g) for g in m.groups())
            # more than the queue holds must be reported as an overrun, never silently lost
            good = (got == n and bad == 0 and overrun == 0) if n <= 512 else (overrun == 1 and got >= 512)
            ok &= good
            print(f"  burst {n:4d}: got={got} bad={bad} peak={peak} overrun={overrun}  "
                  f"{'ok' if good else 'WRONG'}")
            if overrun:
                print("  (overrun is sticky until reset, so later bursts would show it too)")
                break
    print("ALL BURSTS OK" if ok else "FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
