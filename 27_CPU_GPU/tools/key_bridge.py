#!/usr/bin/env python3
"""key_bridge.py -- play wolf3d on the board with the keyboard.

    py 27_CPU_GPU/tools/key_bridge.py --port /dev/cu.usbserial-XXXX

Captures KEYDOWN/KEYUP with pygame (no global macOS keyboard permissions
needed) and sends a 6-byte keyboard-state packet on every change plus a
periodic heartbeat, so a dropped packet never sticks a key:

    0xFE  seq  keymask_lo  keymask_hi  buttons

keymask is a 16-bit bitmask (see KB_* in software/wolf3d/input.h):
    bit0 W   bit1 S   bit2 A   bit3 D
    bit4 left  bit5 right  bit6 up  bit7 down
buttons: bit0 fire (space), bit2 start (r)

Quit with Escape or Ctrl+C; sends an all-zeros packet on the way out so no
key stays stuck on the board.

Requires pygame (or pygame-ce) and pyserial.
"""
import os
import sys
import time

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame  # noqa: E402
import serial  # noqa: E402

# kb_mask bits (must match software/wolf3d/input.h)
KB_W, KB_S, KB_A, KB_D = 0x0001, 0x0002, 0x0004, 0x0008
KB_LEFT, KB_RIGHT, KB_UP, KB_DOWN = 0x0010, 0x0020, 0x0040, 0x0080

BTN_FIRE, BTN_START = 0x01, 0x04   # must match game.h: BTN_START = 0x04u

RATE_HZ = 60            # target packet rate when nothing changes
HEARTBEAT_MS = 16       # resend full state at least this often

KEY_MAP = {
    pygame.K_w: KB_W, pygame.K_s: KB_S,
    pygame.K_a: KB_A, pygame.K_d: KB_D,
    pygame.K_LEFT: KB_LEFT, pygame.K_RIGHT: KB_RIGHT,
    pygame.K_UP: KB_UP, pygame.K_DOWN: KB_DOWN,
}

KEY_NAMES = {
    pygame.K_w: 'W', pygame.K_s: 'S', pygame.K_a: 'A', pygame.K_d: 'D',
    pygame.K_LEFT: 'LEFT', pygame.K_RIGHT: 'RIGHT',
    pygame.K_UP: 'UP', pygame.K_DOWN: 'DOWN',
}


def main():
    import argparse
    ap = argparse.ArgumentParser(
        description="Keyboard bridge for wolf3D on Tang Nano 20k")
    ap.add_argument("--port", required=True,
                    help="serial port the board is on "
                    "(e.g. /dev/cu.usbserial-XXXX)")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    pygame.init()
    pygame.display.set_mode((1, 1))   # we only need the event pump
    pygame.key.set_repeat(0)          # we generate our own repeats via heartbeat

    ser = serial.Serial(args.port, args.baud, timeout=1)
    time.sleep(0.5)                   # let the board settle

    mask = 0
    buttons = 0
    seq = 0
    last_send = 0.0                   # force an immediate first send

    def send():
        nonlocal seq
        pkt = bytes((0xFE, seq & 0xFF,
                     mask & 0xFF, (mask >> 8) & 0xFF,
                     buttons))
        ser.write(pkt)
        seq = (seq + 1) % 256

    def status():
        keys = [KEY_NAMES[k] for k in KEY_MAP if mask & KEY_MAP[k]]
        btns = []
        if buttons & BTN_FIRE:
            btns.append("FIRE")
        if buttons & BTN_START:
            btns.append("START")
        print(f"\r  mask=0x{mask:04x} buttons={'+'.join(btns) or '-'} "
              f"keys={','.join(keys) or '-'}", end="", flush=True)

    print(f"keyboard bridge on {args.port} @ {args.baud} baud")
    print("  W/A/S/D = walk, arrows = turn, SPACE = fire, R = restart")
    print("  Escape or Ctrl+C to quit\n")

    running = True
    try:
        while running:
            now = time.perf_counter()
            for event in pygame.event.get():
                if event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        running = False
                    elif event.key in KEY_MAP:
                        mask |= KEY_MAP[event.key]
                        send()
                        status()
                    elif event.key == pygame.K_SPACE:
                        buttons |= BTN_FIRE
                        send()
                        status()
                    elif event.key == pygame.K_r:
                        buttons |= BTN_START
                        send()
                        status()
                elif event.type == pygame.KEYUP:
                    if event.key in KEY_MAP:
                        mask &= ~KEY_MAP[event.key]
                        send()
                        status()
                    elif event.key == pygame.K_SPACE:
                        buttons &= ~BTN_FIRE
                        send()
                        status()
                    elif event.key == pygame.K_r:
                        buttons &= ~BTN_START
                        send()
                        status()

            # Heartbeat: resend the full state so a dropped packet never
            # sticks a key on the board.  Runs at ~60 Hz to match the
            # game's 1/60 s tick clock (seq advances ~1 per heartbeat).
            if now - last_send >= HEARTBEAT_MS / 1000.0:
                send()
                status()
                last_send = now

            time.sleep(0.002)   # ~500 Hz poll, cheap on the CPU
    except KeyboardInterrupt:
        pass
    finally:
        # Send all-zeros so nothing stays stuck on the board.
        try:
            ser.write(bytes((0xFE, 0, 0, 0, 0)))
            ser.close()
        except Exception:
            pass
        pygame.quit()
        print()


if __name__ == "__main__":
    main()
