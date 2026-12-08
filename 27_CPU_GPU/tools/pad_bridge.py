#!/usr/bin/env python3
"""pad_bridge.py -- play wolf3d on the board with a game controller.

    py 27_CPU_GPU/tools/pad_bridge.py                 # board attached to WSL (default)
    py 27_CPU_GPU/tools/pad_bridge.py --twin          # isoshooter: twin-stick packets
    py 27_CPU_GPU/tools/pad_bridge.py --port COM5     # board on a Windows COM port

About 60 times a second it sends the controller's current state as one
6-byte packet (format in software/wolf3d/input.h):

    0xFF  seq  fwd  strafe  turn  buttons

  fwd/strafe/turn  0..254, 127 = centre (after dead zone and response curve)
  buttons          bit0 fire, bit1 run, bit2 restart
  seq              this bridge's clock in 1/60 s, 0..254, wrapping

Sending the STATE of the sticks (not one key press per step) and a clock is
what keeps the game smooth: the board runs exactly as many 1/60 s game ticks
as really passed, using the newest stick positions, so nothing queues up and
nothing has to catch up when a frame is slow.

Default mapping (Xbox layout; PlayStation pads use the same positions):
    left stick         walk (up/down) and strafe (left/right)
    right stick        turn
    D-pad              walk and turn
    LB / RB            strafe left / right
    RT or A            fire (hold for automatic fire)
    LT or left-stick click   run
    Menu (Start)       restart
    View (Back)        quit the bridge

Requires pygame (or pygame-ce) and, for --port, pyserial.
"""
import argparse
import os
import subprocess
import sys
import time

os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")  # works without focus
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame  # noqa: E402

DEADZONE = 0.18
RATE_HZ = 60
BTN_FIRE, BTN_RUN, BTN_START = 0x01, 0x02, 0x04

# Runs inside WSL: copy stdin to the board's UART, unbuffered.
WSL_FORWARDER = r"""
import os, sys, serial
s = serial.Serial(sys.argv[1], int(sys.argv[2]))
while True:
    b = os.read(0, 256)
    if not b:
        break
    s.write(b)
"""


class WslLink:
    """Board attached to WSL with usbipd: forward bytes through a WSL python."""

    def __init__(self, distro, tty, baud):
        self.p = subprocess.Popen(
            ["wsl", "-d", distro, "-u", "root", "--", "/usr/bin/python3", "-u",
             "-c", WSL_FORWARDER, tty, str(baud)],
            stdin=subprocess.PIPE)

    def write(self, data):
        if self.p.poll() is not None:
            raise SystemExit("WSL serial forwarder exited (is the board attached to WSL?)")
        self.p.stdin.write(data)
        self.p.stdin.flush()

    def close(self):
        try:
            self.p.stdin.close()
            self.p.wait(timeout=3)
        except Exception:
            self.p.kill()


class SerialLink:
    def __init__(self, port, baud):
        import serial
        self.s = serial.Serial(port, baud)

    def write(self, data):
        self.s.write(data)

    def close(self):
        self.s.close()


def shape(v, power):
    """Dead zone, rescale to 0..1, then a response curve (power > 1 gives
    finer control near the centre).  Returns -1..1."""
    a = abs(v)
    if a < DEADZONE:
        return 0.0
    a = min(1.0, (a - DEADZONE) / (1.0 - DEADZONE)) ** power
    return a if v > 0 else -a


def to_byte(v):
    """-1..1 -> 0..254 with 127 = centre (0xFF is reserved for packet start)."""
    return max(0, min(254, 127 + round(v * 127)))


class Pad:
    """Standardised reading via SDL's game-controller layer, joystick API as fallback."""

    def __init__(self):
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            raise SystemExit("no controller found -- connect it and run again")
        self.ctl = None
        try:
            from pygame._sdl2 import controller
            controller.init()
            if controller.is_controller(0):
                self.ctl = controller.Controller(0)
                self.name = self.ctl.name
        except Exception:
            self.ctl = None
        if self.ctl is None:
            self.js = pygame.joystick.Joystick(0)
            self.name = self.js.get_name()

    def read(self):
        """Return dict of sticks (-1..1, y down = +), triggers (0..1) and buttons."""
        if self.ctl is not None:
            c, g = pygame, self.ctl
            ax = lambda a: g.get_axis(a) / 32767.0  # noqa: E731
            bt = g.get_button
            return dict(
                lx=ax(c.CONTROLLER_AXIS_LEFTX), ly=ax(c.CONTROLLER_AXIS_LEFTY),
                rx=ax(c.CONTROLLER_AXIS_RIGHTX), ry=ax(c.CONTROLLER_AXIS_RIGHTY),
                lt=max(0.0, ax(c.CONTROLLER_AXIS_TRIGGERLEFT)),
                rt=max(0.0, ax(c.CONTROLLER_AXIS_TRIGGERRIGHT)),
                up=bt(c.CONTROLLER_BUTTON_DPAD_UP), down=bt(c.CONTROLLER_BUTTON_DPAD_DOWN),
                left=bt(c.CONTROLLER_BUTTON_DPAD_LEFT), right=bt(c.CONTROLLER_BUTTON_DPAD_RIGHT),
                lb=bt(c.CONTROLLER_BUTTON_LEFTSHOULDER), rb=bt(c.CONTROLLER_BUTTON_RIGHTSHOULDER),
                a=bt(c.CONTROLLER_BUTTON_A), b=bt(c.CONTROLLER_BUTTON_B),
                ls=bt(c.CONTROLLER_BUTTON_LEFTSTICK),
                start=bt(c.CONTROLLER_BUTTON_START), back=bt(c.CONTROLLER_BUTTON_BACK))
        j = self.js  # XInput-style layout
        hx, hy = j.get_hat(0) if j.get_numhats() else (0, 0)
        trig = lambda i: (j.get_axis(i) + 1) / 2 if j.get_numaxes() > i else 0.0  # noqa: E731
        return dict(lx=j.get_axis(0), ly=j.get_axis(1), rx=j.get_axis(2),
                    ry=j.get_axis(3) if j.get_numaxes() > 3 else 0.0,
                    lt=trig(4), rt=trig(5),
                    up=hy > 0, down=hy < 0, left=hx < 0, right=hx > 0,
                    lb=j.get_button(4), rb=j.get_button(5), a=j.get_button(0),
                    b=j.get_button(1),
                    ls=j.get_button(8) if j.get_numbuttons() > 8 else 0,
                    start=j.get_button(7), back=j.get_button(6))


TURN_SCALE = 0.55      # full stick turns at 55% of the game's maximum rate


def packet(s, seq, turn_scale=None):
    if turn_scale is None:
        turn_scale = TURN_SCALE
    fwd = -shape(s["ly"], 1.2)
    if s["up"]:
        fwd = 1.0
    elif s["down"]:
        fwd = -1.0
    strafe = shape(s["lx"], 1.2)
    if s["lb"]:
        strafe = -1.0
    elif s["rb"]:
        strafe = 1.0
    turn = shape(s["rx"], 1.8)
    if s["left"]:
        turn = -0.7
    elif s["right"]:
        turn = 0.7
    turn *= turn_scale
    buttons = 0
    if s["rt"] > 0.4 or s["a"]:
        buttons |= BTN_FIRE
    if s["lt"] > 0.4 or s["ls"]:
        buttons |= BTN_RUN
    if s["start"]:
        buttons |= BTN_START
    return bytes((0xFF, seq, to_byte(fwd), to_byte(strafe), to_byte(turn), buttons))


def packet_twin(s, seq):
    """Twin-stick packet for isoshooter (software/isoshooter/input.h):
    0xFF seq mx my ax ay buttons, sticks in screen directions (y down)."""
    mx, my = shape(s["lx"], 1.0), shape(s["ly"], 1.0)
    if s["up"] or s["down"] or s["left"] or s["right"]:
        mx = (1.0 if s["right"] else -1.0 if s["left"] else 0.0)
        my = (1.0 if s["down"] else -1.0 if s["up"] else 0.0)
    ax, ay = shape(s["rx"], 1.0), shape(s["ry"], 1.0)
    buttons = 0
    if s["rt"] > 0.4 or s["a"]:
        buttons |= BTN_FIRE
    if s["lt"] > 0.4 or s["b"] or s["lb"]:
        buttons |= 0x02                         # dash
    if s["start"]:
        buttons |= BTN_START
    return bytes((0xFF, seq, to_byte(mx), to_byte(my), to_byte(ax), to_byte(ay), buttons))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", help="Windows COM port; omit when the board is attached to WSL")
    ap.add_argument("--tty", default="/dev/ttyUSB1", help="board UART inside WSL (default /dev/ttyUSB1)")
    ap.add_argument("--distro", default="Ubuntu")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--turn", type=float, default=TURN_SCALE,
                    help=f"turn sensitivity, 0.1..1.0 (default {TURN_SCALE})")
    ap.add_argument("--twin", action="store_true",
                    help="twin-stick packets for isoshooter (left stick move, right stick aim)")
    args = ap.parse_args()

    pygame.init()
    pad = Pad()
    link = SerialLink(args.port, args.baud) if args.port else WslLink(args.distro, args.tty, args.baud)
    print(f"controller: {pad.name}")
    print(f"sending to {args.port or args.tty + ' (WSL)'} -- View/Back or Ctrl+C to stop")

    t0 = time.perf_counter()
    next_send = t0
    last_status = ""
    try:
        while True:
            pygame.event.pump()
            s = pad.read()
            if s["back"]:
                break
            now = time.perf_counter()
            seq = int((now - t0) * RATE_HZ) % 255     # the game's clock, 1/60 s ticks
            pkt = packet_twin(s, seq) if args.twin else packet(s, seq, args.turn)
            link.write(pkt)

            if args.twin:
                status = (f"move {pkt[2] - 127:+4d},{pkt[3] - 127:+4d}  "
                          f"aim {pkt[4] - 127:+4d},{pkt[5] - 127:+4d}  "
                          f"{'FIRE ' if pkt[6] & BTN_FIRE else '     '}"
                          f"{'DASH ' if pkt[6] & 0x02 else '     '}")
            else:
                status = (f"walk {pkt[2] - 127:+4d}  strafe {pkt[3] - 127:+4d}  "
                          f"turn {pkt[4] - 127:+4d}  "
                          f"{'FIRE ' if pkt[5] & BTN_FIRE else '     '}"
                          f"{'RUN ' if pkt[5] & BTN_RUN else '    '}")
            if status != last_status:
                print("\r  " + status, end="", flush=True)
                last_status = status

            next_send += 1.0 / RATE_HZ
            delay = next_send - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_send = time.perf_counter()        # fell behind: do not burst
    except KeyboardInterrupt:
        pass
    finally:
        print()
        link.close()
        pygame.quit()


if __name__ == "__main__":
    sys.exit(main())
