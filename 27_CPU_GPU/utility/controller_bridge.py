#!/usr/bin/env python3
"""controller_bridge.py -- play the Space Invaders 3D game with a controller.

    py utility/controller_bridge.py               # finds the Arduino by itself
    py utility/controller_bridge.py --port COM5   # or say which port
    py utility/controller_bridge.py --list        # show the serial ports

Reads a game controller (or the keyboard, while this window has focus) and
sends its state to the Arduino over USB 60 times a second. The Arduino runs the
game and sends the scene to the FPGA. The window shows what's being sent and
the game's own numbers, which the Arduino reports back 4 times a second.

Packet (7 bytes), the same layout the sketch's Controller reads:
    0xFF  seq  aimX  aimY  roll  throttle  buttons
    aimX / aimY / roll / throttle: 0..254, 127 = centre (0xFF only starts a packet)
    buttons: bit0 fire, bit2 start
    seq: counts 0..254 so the Arduino could spot lost packets

Controller (Xbox layout; PlayStation pads use the same positions):
    right stick          aim: turn the ship's nose
    left stick           up / down = throttle, left / right = roll
    RT or A              fire (hold for auto fire)
    Start / Menu         start a game
    View / Back          quit this window
Keyboard: arrows aim, W/S throttle, A/D roll, Space fire, Enter start, Esc quit.

Requires pygame (or pygame-ce) and pyserial:  py -m pip install pygame-ce pyserial
"""
import argparse
import os
import sys
import time

os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")   # works without focus
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame  # noqa: E402
import serial  # noqa: E402
from serial.tools import list_ports  # noqa: E402

BAUD = 250000                 # must match PC_BAUD in the sketch (exact on a 16 MHz board)
RATE_HZ = 60
DEADZONE = 0.15
FIRE, START = 0x01, 0x04

# USB vendor ids of common Arduino boards and their USB-serial chips
ARDUINO_VIDS = {0x2341, 0x2A03, 0x1A86, 0x0403, 0x10C4}

# colours for the window
BG = (12, 10, 24)
PANEL = (28, 24, 52)
INK = (235, 235, 245)
DIM = (130, 125, 165)
GREEN = (90, 230, 120)
CYAN = (80, 200, 255)
MAGENTA = (240, 95, 220)
RED = (255, 85, 80)
YELLOW = (255, 225, 70)


# ---- controller ---------------------------------------------------------------

class Pad:
    """The first game controller, through SDL's standard layout when it knows the pad."""

    def __init__(self, index):
        self.ctl = None
        try:
            from pygame._sdl2 import controller
            controller.init()
            if controller.is_controller(index):
                self.ctl = controller.Controller(index)
                self.name = self.ctl.name
        except Exception:
            self.ctl = None
        if self.ctl is None:
            self.js = pygame.joystick.Joystick(index)
            self.name = self.js.get_name()

    def read(self):
        """sticks -1..1 (x, y = left stick, rx, ry = right stick), trigger 0..1, buttons as bools"""
        if self.ctl is not None:
            c, g = pygame, self.ctl
            ax = lambda a: g.get_axis(a) / 32767.0  # noqa: E731
            bt = g.get_button
            return dict(
                x=ax(c.CONTROLLER_AXIS_LEFTX), y=ax(c.CONTROLLER_AXIS_LEFTY),
                rx=ax(c.CONTROLLER_AXIS_RIGHTX), ry=ax(c.CONTROLLER_AXIS_RIGHTY),
                rt=max(0.0, ax(c.CONTROLLER_AXIS_TRIGGERRIGHT)),
                left=bt(c.CONTROLLER_BUTTON_DPAD_LEFT), right=bt(c.CONTROLLER_BUTTON_DPAD_RIGHT),
                a=bt(c.CONTROLLER_BUTTON_A), b=bt(c.CONTROLLER_BUTTON_B),
                start=bt(c.CONTROLLER_BUTTON_START), back=bt(c.CONTROLLER_BUTTON_BACK))
        j = self.js                                       # plain joystick: XInput-style guess
        hx, _ = j.get_hat(0) if j.get_numhats() else (0, 0)
        n = j.get_numbuttons()
        btn = lambda i: bool(j.get_button(i)) if n > i else False  # noqa: E731
        return dict(x=j.get_axis(0), y=j.get_axis(1) if j.get_numaxes() > 1 else 0.0,
                    rx=j.get_axis(2) if j.get_numaxes() > 3 else 0.0,
                    ry=j.get_axis(3) if j.get_numaxes() > 3 else 0.0,
                    rt=(j.get_axis(5) + 1) / 2 if j.get_numaxes() > 5 else 0.0,
                    left=hx < 0, right=hx > 0, a=btn(0), b=btn(1), start=btn(7), back=btn(6))


def deadzone(v):
    """no drift near the centre, full range at the edge, gentle in between"""
    if abs(v) < DEADZONE:
        return 0.0
    v = (abs(v) - DEADZONE) / (1 - DEADZONE) * (1 if v > 0 else -1)
    return v * abs(v) ** 0.5


def to_byte(v):
    """-1..1 -> 0..254 with 127 = centre"""
    return max(0, min(254, round(127 + v * 127)))


# ---- serial link to the Arduino ---------------------------------------------------

def find_arduino():
    ports = list(list_ports.comports())
    for p in ports:
        if p.vid in ARDUINO_VIDS or "arduino" in (p.description or "").lower():
            return p.device
    return ports[0].device if len(ports) == 1 else None


class Link:
    """Keeps the port open, reopens it if the Arduino is unplugged, collects telemetry."""

    def __init__(self, port):
        self.wanted = port
        self.port = None
        self.ser = None
        self.next_try = 0.0
        self.partial = b""
        self.telemetry = {}
        self.last_telemetry = 0.0
        self.sent = 0

    def ok(self):
        return self.ser is not None

    def poll(self):
        now = time.monotonic()
        if self.ser is None and now >= self.next_try:
            self.next_try = now + 1.0
            port = self.wanted or find_arduino()
            if port:
                try:
                    s = serial.Serial()
                    s.port, s.baudrate, s.timeout, s.write_timeout = port, BAUD, 0, 0.05
                    s.dtr = False          # don't reset the Arduino when the port opens
                    s.open()
                    self.ser, self.port = s, port
                except (serial.SerialException, OSError):
                    self.ser = None
        if self.ser is None:
            return
        try:
            data = self.ser.read(4096)
        except (serial.SerialException, OSError):
            self.drop()
            return
        self.partial += data
        while b"\n" in self.partial:
            line, self.partial = self.partial.split(b"\n", 1)
            text = line.decode("ascii", "replace").strip()
            if text.startswith("SI "):
                fields = dict(kv.split("=", 1) for kv in text[3:].split(" ") if "=" in kv)
                state = text.split("state=", 1)[1] if "state=" in text else ""
                fields["state"] = state
                self.telemetry = fields
                self.last_telemetry = now
        if len(self.partial) > 512:
            self.partial = b""

    def send(self, packet):
        if self.ser is None:
            return
        try:
            self.ser.write(packet)
            self.sent += 1
        except serial.SerialTimeoutException:
            pass
        except (serial.SerialException, OSError):
            self.drop()

    def drop(self):
        try:
            self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.telemetry = {}

    def close(self):
        if self.ser is not None:
            self.ser.close()


# ---- the window --------------------------------------------------------------------

def draw(screen, fonts, pad_name, state, link, keyboard):
    big, mid, small = fonts
    screen.fill(BG)
    W, H = screen.get_size()

    def text(s, font, colour, x, y, anchor="topleft"):
        img = font.render(s, True, colour)
        r = img.get_rect(**{anchor: (x, y)})
        screen.blit(img, r)
        return r

    # title + connection lights
    text("SPACE INVADERS 3D  ·  controller bridge", mid, INK, 20, 14)
    lights = [("controller", pad_name is not None or keyboard, pad_name or ("keyboard" if keyboard else "none")),
              ("arduino", link.ok(), link.port or "searching..."),
              ("game", time.monotonic() - link.last_telemetry < 1.0, link.telemetry.get("state", "no reply").lower())]
    for i, (label, good, detail) in enumerate(lights):
        x = 20 + i * 205
        pygame.draw.circle(screen, GREEN if good else RED, (x + 7, 58), 6)
        text(label, small, INK, x + 20, 49)
        text(detail[:22], small, DIM, x + 20, 67)

    # left panel: what's being sent
    panel = pygame.Rect(20, 100, 260, H - 150)
    pygame.draw.rect(screen, PANEL, panel, border_radius=10)
    text("sending", small, DIM, panel.x + 14, panel.y + 10)

    def stick(cx, cy, x, y, label, colour):
        r = 40
        pygame.draw.circle(screen, DIM, (cx, cy), r, 2)
        pygame.draw.line(screen, DIM, (cx - r, cy), (cx + r, cy), 1)
        pygame.draw.line(screen, DIM, (cx, cy - r), (cx, cy + r), 1)
        pygame.draw.circle(screen, colour, (int(cx + x * r), int(cy + y * r)), 8)
        text(label, small, INK, cx, cy + r + 8, "midtop")

    stick(panel.x + 68, panel.y + 85, state["roll"], state["throttle"], "throttle / roll", GREEN)
    stick(panel.x + 192, panel.y + 85, state["aim_x"], state["aim_y"], "aim", CYAN)
    for i, (label, on, colour) in enumerate([("FIRE", state["fire"], YELLOW),
                                             ("START", state["start"], GREEN)]):
        b = pygame.Rect(panel.x + 12 + i * 80, panel.y + 160, 74, 30)
        pygame.draw.rect(screen, colour if on else BG, b, border_radius=8)
        pygame.draw.rect(screen, colour, b, 2, border_radius=8)
        text(label, small, BG if on else colour, b.centerx, b.centery, "center")
    text(f"{link.sent} packets sent", small, DIM, panel.x + 14, panel.bottom - 28)

    # right panel: the game's own numbers
    panel = pygame.Rect(300, 100, W - 320, H - 150)
    pygame.draw.rect(screen, PANEL, panel, border_radius=10)
    t = link.telemetry
    text("score", small, DIM, panel.x + 16, panel.y + 10)
    text(t.get("score", "-"), big, INK, panel.x + 16, panel.y + 28)
    rows = [("wave", t.get("wave", "-"), CYAN),
            ("hp", t.get("hp", "-"), GREEN), ("enemies left", t.get("enemies", "-"), MAGENTA),
            ("frames/s to FPGA", t.get("fps", "-"), YELLOW), ("objects / frame", t.get("packets", "-"), INK),
            ("Arduino busy", t.get("busy", "-"), DIM)]
    for i, (label, value, colour) in enumerate(rows):
        y = panel.y + 92 + i * 22
        text(label, small, DIM, panel.x + 16, y)
        text(str(value), small, colour, panel.right - 16, y, "topright")

    text("right stick / arrows aim   left stick / WASD throttle + roll   RT / A / space fire   Start / Enter play",
         small, DIM, W // 2, H - 32, "midtop")
    pygame.display.flip()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", help="the Arduino's serial port, e.g. COM5 (default: find it)")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    args = ap.parse_args()

    if args.list:
        for p in list_ports.comports():
            vid = f"{p.vid:04X}" if p.vid is not None else "----"
            print(f"{p.device:8s} vid {vid}  {p.description}")
        return

    pygame.init()
    pygame.joystick.init()
    screen = pygame.display.set_mode((640, 400))
    pygame.display.set_caption("Space Invaders 3D - controller bridge")
    fonts = (pygame.font.SysFont("consolas,menlo,monospace", 44, bold=True),
             pygame.font.SysFont("segoeui,helvetica,arial", 20, bold=True),
             pygame.font.SysFont("segoeui,helvetica,arial", 15))
    clock = pygame.time.Clock()
    link = Link(args.port)
    pad = Pad(0) if pygame.joystick.get_count() else None
    seq = 0

    try:
        while True:
            quit_now = False
            for e in pygame.event.get():
                if e.type == pygame.QUIT:
                    quit_now = True
                elif e.type == pygame.KEYDOWN and e.key == pygame.K_ESCAPE:
                    quit_now = True
                elif e.type == pygame.JOYDEVICEADDED and pad is None:
                    pad = Pad(e.device_index)
                elif e.type == pygame.JOYDEVICEREMOVED:
                    pad = Pad(0) if pygame.joystick.get_count() else None

            # Everything is in the pad's own sense: -1 = left / up, +1 = right / down.
            # (The sketch turns "up" into nose-up and more throttle.)
            keys = pygame.key.get_pressed()
            keyboard = pygame.key.get_focused()
            state = dict(aim_x=float(keys[pygame.K_RIGHT] - keys[pygame.K_LEFT]),
                         aim_y=float(keys[pygame.K_DOWN] - keys[pygame.K_UP]),
                         roll=float(keys[pygame.K_d] - keys[pygame.K_a]),
                         throttle=float(keys[pygame.K_s] - keys[pygame.K_w]),
                         fire=bool(keys[pygame.K_SPACE]),
                         start=bool(keys[pygame.K_RETURN]))
            if pad is not None:
                try:
                    s = pad.read()
                except pygame.error:
                    pad = None
                    s = None
                if s is not None:
                    # a key that's held down wins over the stick it replaces
                    for name, axis in (("aim_x", "rx"), ("aim_y", "ry"), ("roll", "x"), ("throttle", "y")):
                        if state[name] == 0.0:
                            state[name] = max(-1.0, min(1.0, deadzone(s[axis])))
                    state["fire"] |= bool(s["a"]) or s["rt"] > 0.3
                    state["start"] |= bool(s["start"])
                    quit_now |= bool(s["back"])
            if quit_now:
                break

            buttons = (FIRE if state["fire"] else 0) | (START if state["start"] else 0)
            link.send(bytes((0xFF, seq, to_byte(state["aim_x"]), to_byte(state["aim_y"]),
                             to_byte(state["roll"]), to_byte(state["throttle"]), buttons)))
            seq = (seq + 1) % 255
            link.poll()

            draw(screen, fonts, pad.name if pad else None, state, link, keyboard)
            clock.tick(RATE_HZ)
    finally:
        link.close()
        pygame.quit()


if __name__ == "__main__":
    sys.exit(main())
