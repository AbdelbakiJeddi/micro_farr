#!/usr/bin/env python3
"""Draws the system diagrams of the micro_farr firmware as SVG files.

    python3 docs/diagrams/tools/make_diagrams.py [--png]

Standard library only. --png also writes a PNG next to every SVG and needs the
cairosvg package. Numbers shown here (priorities, cores, stacks, queue lengths)
mirror main/app_config.h and main/app_ipc.c: change them in both places.
"""
from __future__ import annotations

import argparse
import os
from xml.sax.saxutils import escape

HERE = os.path.dirname(os.path.abspath(__file__))
DIAGRAMS = os.path.dirname(HERE)          # docs/diagrams
DOCS = os.path.dirname(DIAGRAMS)          # docs

# ---- palette (matches docs/learn/freertos/assets/course.css) ----
INK = "#111111"; MUT = "#4a5058"; FAINT = "#868e96"
LINE = "#e4e1da"; PAPER = "#faf9f7"; WHITE = "#ffffff"
BLUE = "#1c7ed6"; BLUE_T = "#e7f1fc"; BLUE_L = "#a5d8ff"   # sensor, fast side
MOTION = "#1864ab"                                          # motion task
ORANGE = "#e8590c"; ORANGE_T = "#fff4ec"                    # app, slow side
VIOLET = "#7048e8"; VIOLET_T = "#f3f0ff"                    # app_ipc
RED = "#c92a2a"; RED_T = "#fff5f5"                          # faults
FONT = "'Segoe UI', system-ui, -apple-system, 'Helvetica Neue', Arial, 'DejaVu Sans', sans-serif"

ICONS = {
    "sensor": '<circle cx="12" cy="12" r="1.7" fill="currentColor" stroke="none"/>'
              '<path d="M8.4 8.4a5.1 5.1 0 0 1 7.2 0M15.6 15.6a5.1 5.1 0 0 1-7.2 0'
              'M5.5 5.5a9.2 9.2 0 0 1 13 0M18.5 18.5a9.2 9.2 0 0 1-13 0"/>',
    "motion": '<path d="M4.5 17.5a7.5 7.5 0 1 1 15 0"/><path d="M12 17.5l4.3-6.4"/>'
              '<circle cx="12" cy="17.5" r="1.6" fill="currentColor" stroke="none"/>',
    "drivers": '<rect x="7" y="7" width="10" height="10" rx="1.5"/>'
               '<path d="M10 7V4M14 7V4M10 20v-3M14 20v-3M7 10H4M7 14H4M20 10h-3M20 14h-3"/>',
    "motors": '<circle cx="12" cy="12" r="8"/><circle cx="12" cy="12" r="2.2"/>'
              '<path d="M12 4.5v5.3M12 14.2v5.3M4.5 12h5.3M14.2 12h5.3"/>',
    "app": '<rect x="4" y="4" width="7" height="6" rx="1.5"/><rect x="13" y="4" width="7" height="6" rx="1.5"/>'
           '<rect x="4" y="14" width="7" height="6" rx="1.5"/><rect x="13" y="14" width="7" height="6" rx="1.5"/>',
    "oled": '<rect x="3" y="5" width="18" height="12" rx="2"/><path d="M9 20h6M12 17v3"/>',
    "ipc": '<path d="M4 9h13M14 5.5 17.5 9 14 12.5M20 15H7M10 11.5 6.5 15 10 18.5"/>',
    "flag": '<path d="M6 21V4M6 5h11l-2.2 3.2L17 11.5H6"/>',
    "shield": '<path d="M12 3l7 2.8v5.4c0 4.6-3 7.9-7 9.8-4-1.9-7-5.2-7-9.8V5.8z"/>',
    "clock": '<circle cx="12" cy="12" r="8.5"/><path d="M12 7.5V12l3 2"/>',
    "cycle": '<path d="M20 12a8 8 0 1 1-2.3-5.6M20 4v5h-5"/>',
    "table": '<rect x="4" y="5" width="16" height="14" rx="2"/><path d="M4 10h16M10 10v9"/>',
    "swap": '<path d="M7 8h11M15 4.5 18.5 8 15 11.5M17 16H6M9 12.5 5.5 16 9 19.5"/>',
    "menu": '<path d="M5 12h14M5 7h14M5 17h14"/>',
    "state": '<circle cx="6" cy="6" r="2.5"/><circle cx="18" cy="6" r="2.5"/>'
             '<circle cx="6" cy="18" r="2.5"/><circle cx="18" cy="18" r="2.5"/>'
             '<path d="M8.5 6h7M6 8.5v7M18 8.5v7"/>',
}


def tw(s: str, size: float, weight: str = "normal") -> float:
    """Rough text width. Sized for a wide fallback font, so real text never overflows."""
    return len(s) * size * (0.64 if weight == "bold" else 0.59)


def fmt(v: float) -> str:
    return f"{v:.1f}".rstrip("0").rstrip(".")


class Svg:
    """Tiny SVG builder: everything is positioned by hand, helpers keep the style uniform."""

    def __init__(self, width: int, height: int):
        self.w, self.h = width, height
        self.parts: list[str] = []
        self.colours: set[str] = set()

    # ---- primitives ----
    def text(self, x, y, s, size=13, weight="normal", fill=INK, anchor="start"):
        w = f' font-weight="{weight}"' if weight != "normal" else ""
        self.parts.append(f'<text x="{fmt(x)}" y="{fmt(y)}" font-size="{fmt(size)}"{w} '
                          f'fill="{fill}" text-anchor="{anchor}">{escape(s)}</text>')

    def lines(self, x, y, rows, leading=18, **kw):
        for i, row in enumerate(rows):
            self.text(x, y + i * leading, row, **kw)

    def rect(self, x, y, w, h, fill=WHITE, stroke=None, sw=1.5, rx=12, dash=None,
             shadow=False, opacity=None):
        a = f'<rect x="{fmt(x)}" y="{fmt(y)}" width="{fmt(w)}" height="{fmt(h)}" rx="{fmt(rx)}" fill="{fill}"'
        if stroke:
            a += f' stroke="{stroke}" stroke-width="{fmt(sw)}"'
            self.colours.add(stroke)
        if dash:
            a += f' stroke-dasharray="{dash}"'
        if opacity is not None:
            a += f' fill-opacity="{fmt(opacity)}"'
        if shadow:
            a += ' filter="url(#shadow)"'
        self.parts.append(a + "/>")

    def circle(self, cx, cy, r, fill, stroke=None, sw=1.5):
        s = f'<circle cx="{fmt(cx)}" cy="{fmt(cy)}" r="{fmt(r)}" fill="{fill}"'
        if stroke:
            s += f' stroke="{stroke}" stroke-width="{fmt(sw)}"'
        self.parts.append(s + "/>")

    def _tail(self, color, sw, head, dash):
        a = f' stroke="{color}" stroke-width="{fmt(sw)}" fill="none" stroke-linecap="round" stroke-linejoin="round"'
        if head:
            a += f' marker-end="url(#ah-{color[1:]})"'
            self.colours.add(color)
        if dash:
            a += f' stroke-dasharray="{dash}"'
        return a

    def line(self, x1, y1, x2, y2, color=MUT, sw=2, head=True, dash=None):
        self.parts.append(f'<line x1="{fmt(x1)}" y1="{fmt(y1)}" x2="{fmt(x2)}" y2="{fmt(y2)}"'
                          + self._tail(color, sw, head, dash) + "/>")

    def path(self, d, color=MUT, sw=2, head=True, dash=None):
        self.parts.append(f'<path d="{d}"' + self._tail(color, sw, head, dash) + "/>")

    def icon(self, name, x, y, size, color):
        self.parts.append(f'<use xlink:href="#i-{name}" x="{fmt(x)}" y="{fmt(y)}" '
                          f'width="{fmt(size)}" height="{fmt(size)}" style="color:{color}"/>')

    # ---- composites ----
    def chip(self, cx, cy, label, color, size=12.5, weight="bold", fill=WHITE, pad=9):
        """A label on a white pill, so it stays readable where it crosses a line."""
        w = tw(label, size, weight) + 2 * pad
        self.rect(cx - w / 2, cy - 12, w, 24, fill=fill, rx=12)
        self.text(cx, cy + size * 0.35, label, size, weight, color, "middle")
        return w

    def tag(self, x, y, label, color, fill):
        """Tinted pill, left edge at x, vertically centred on y. Returns its right edge."""
        w = tw(label, 12.5, "bold") + 20
        self.rect(x, y - 13, w, 26, fill=fill, stroke=color, sw=1, rx=13)
        self.text(x + w / 2, y + 4.5, label, 12.5, "bold", color, "middle")
        return x + w

    def card(self, x, y, w, h, color, icon, title, rows=(), sub=None, fill=WHITE, sw=1.5):
        """Box with an icon tile, a title, an optional one-line sub and body lines."""
        self.rect(x, y, w, h, fill=fill, stroke=color, sw=sw, rx=12, shadow=True)
        if icon:
            self.rect(x + 16, y + 16, 36, 36, fill=color, rx=9)
            self.icon(icon, x + 23, y + 23, 22, WHITE)
        tx = x + 66 if icon else x + 18
        if sub is not None:
            self.text(tx, y + 33, title, 16, "bold")
            self.text(tx, y + 52, sub, 12.5, fill=MUT)
        else:
            self.text(tx, y + 40, title, 17, "bold")
        self.lines(x + 18, y + 82, rows, 18, size=13, fill=MUT)

    def header(self, title, subtitle, color=MUT):
        self.rect(28, 30, 5, 28, fill=ORANGE, rx=2.5)
        self.text(46, 52, title, 26, "bold")
        self.text(46, 78, subtitle, 14, fill=color)

    def section(self, y, num, title, note=None):
        self.rect(48, y - 20, 28, 28, fill=INK, rx=8)
        self.text(62, y, num, 14, "bold", WHITE, "middle")
        self.text(90, y, title, 18, "bold")
        if note:
            self.text(90 + tw(title, 18, "bold") + 16, y, note, 13, fill=MUT)

    def step(self, x, y, w, h, n, color, l1, l2, fill=WHITE, stroke=LINE):
        self.rect(x, y, w, h, fill=fill, stroke=stroke, rx=12, shadow=True)
        self.circle(x + 30, y + h / 2, 14, color)
        self.text(x + 30, y + h / 2 + 4.5, str(n), 13, "bold", WHITE, "middle")
        self.text(x + 56, y + 31, l1, 13)
        self.text(x + 56, y + 50, l2, 13, fill=MUT)

    # ---- output ----
    def render(self) -> str:
        heads = "".join(
            f'<marker id="ah-{c[1:]}" markerUnits="userSpaceOnUse" markerWidth="10" markerHeight="10" '
            f'refX="8.5" refY="5" orient="auto"><path d="M0,0 L10,5 L0,10 z" fill="{c}"/></marker>'
            for c in sorted(self.colours))
        icons = "".join(f'<symbol id="i-{k}" viewBox="0 0 24 24">{v}</symbol>' for k, v in ICONS.items())
        style = (f'xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" '
                 f'width="{self.w}" height="{self.h}" viewBox="0 0 {self.w} {self.h}" font-family="{FONT}"')
        return (f'<svg {style}>\n<defs>\n<style>symbol{{fill:none;stroke:currentColor;stroke-width:2;'
                f'stroke-linecap:round;stroke-linejoin:round}}</style>\n'
                f'<filter id="shadow" x="-10%" y="-10%" width="120%" height="130%">'
                f'<feDropShadow dx="0" dy="2" stdDeviation="3" flood-color="#1f2937" flood-opacity="0.12"/></filter>\n'
                f'{icons}\n{heads}\n</defs>\n<rect width="{self.w}" height="{self.h}" fill="{WHITE}"/>\n'
                + "\n".join(self.parts) + "\n</svg>\n")


# =====================================================================
# Summary sheet
# =====================================================================
def overview() -> Svg:
    s = Svg(1500, 1010)
    s.header("micro_farr: the tasks and how they talk",
             "Three FreeRTOS tasks on two cores. The fast side controls the robot, the slow side decides "
             "and displays, and app_ipc joins the two.")
    x = 1460
    for label, col, tint in (("app_ipc", VIOLET, VIOLET_T), ("core 0: the slow side", ORANGE, ORANGE_T),
                             ("core 1: the fast side", BLUE, BLUE_T)):
        x -= tw(label, 12.5, "bold") + 20
        s.tag(x, 53, label, col, tint)
        x -= 12

    s.section(132, "1", "The two cores")
    s.rect(890, 176, 120, 404, fill=VIOLET_T, stroke=VIOLET, dash="6 5", rx=14)       # the bridge
    s.rect(40, 176, 850, 404, fill=BLUE_T, stroke=BLUE, rx=16)
    s.rect(1010, 176, 450, 404, fill=ORANGE_T, stroke=ORANGE, rx=16)
    for x0, name, rest, col in ((64, "CORE 1", "the fast side: sensing and control", BLUE),
                                (1034, "CORE 0", "the slow side: decisions and display", ORANGE)):
        s.text(x0, 204, name, 15, "bold", col)
        s.text(x0 + tw(name, 15, "bold") + 8, 204, rest, 13, fill=col)

    # core 1
    s.card(72, 228, 230, 132, BLUE, "sensor", "sensor",
           ["priority 9, stack 4096", "wakes 100 times a second", "on a fixed schedule"])
    s.card(72, 404, 230, 76, FAINT, "drivers", "Drivers", sub="ToF, IMU, encoders", fill=PAPER)
    s.line(187, 362, 187, 401, FAINT)
    s.lines(202, 378, ["reads distances,", "heading, wheel turns"], 16, size=12, fill=MUT)

    s.card(560, 224, 280, 132, MOTION, "motion", "motion",
           ["priority 10, stack 4096", "one control step", "for every snapshot"], sw=2.5)
    s.card(560, 404, 280, 76, BLUE, "motors", "Motors", sub="left and right wheels", fill=BLUE_T)
    s.line(700, 358, 700, 401, FAINT)
    s.text(714, 384, "sets the motor power", 12, fill=MUT)

    s.line(304, 290, 557, 290, BLUE, sw=3)
    s.text(431, 258, "overwrites the newest snapshot", 12.5, "bold", BLUE, "middle")
    s.text(431, 277, "raises the flag: new snapshot ready", 12.5, fill=BLUE, anchor="middle")
    s.lines(431, 312, ["the snapshot box holds one item,", "so nothing stale is kept"], 16,
            size=12, fill=FAINT, anchor="middle")

    s.rect(72, 496, 768, 74, fill=WHITE, rx=10)
    s.rect(72, 496, 4, 74, fill=RED)
    s.text(90, 518, "motion outranks sensor", 13.5, "bold", RED)
    s.lines(90, 537, ["The moment the flag is raised, motion takes over from sensor. It works out one control",
                      "step and sets the motor power. Only then does sensor finish its loop and sleep."],
            17, size=12.5, fill=INK)

    # core 0
    s.card(1050, 228, 380, 132, ORANGE, "app", "app",
           ["priority 3, stack 8192", "menu, explore, speed run, tuner, fault",
            "may look at the newest snapshot"])
    s.card(1050, 404, 380, 76, ORANGE, "oled", "OLED and buttons",
           sub="draws the screen, polls the buttons", fill=ORANGE_T)
    s.line(1240, 362, 1240, 401, FAINT)
    s.text(1254, 384, "draws, polls", 12, fill=MUT)
    s.lines(1050, 530, ["The app shares this core with the", "ESP-IDF system tasks."], 18, size=13, fill=MUT)

    # the bridge
    s.line(1048, 290, 843, 290, ORANGE, sw=3)
    s.chip(945, 275, "sends move commands", ORANGE)
    s.line(840, 330, 1038, 330, ORANGE, sw=3)
    s.chip(945, 346, "reports its status", ORANGE)
    s.text(950, 470, "app_ipc", 14.5, "bold", VIOLET, "middle")
    s.text(950, 490, "the only bridge", 12, fill=VIOLET, anchor="middle")

    # one cycle
    s.section(620, "2", "One cycle, in time order", "it repeats 100 times every second")
    steps = [
        (BLUE, "sensor wakes up on schedule", "after its fixed 10 ms delay"),
        (BLUE, "sensor reads the distances, the", "heading and the wheel counters"),
        (BLUE, "sensor replaces the old snapshot", "with the new one"),
        (BLUE, "sensor raises the flag:", "a new snapshot is ready"),
        (MOTION, "motion wakes up and", "takes over from sensor"),
        (MOTION, "motion takes in the move", "commands that the app queued"),
        (MOTION, "motion reads the snapshot", "and works out one control step"),
        (MOTION, "motion sets the motor power,", "then sleeps until the next snapshot"),
    ]
    for i, (col, l1, l2) in enumerate(steps):
        row, col_i = divmod(i, 4)
        x = 40 + col_i * 360
        y = 644 + row * 100
        s.step(x, y, 340, 74, i + 1, col, l1, l2)
        if row == 0 and col_i < 3:          # read row 1 left to right
            s.line(x + 342, y + 37, x + 357, y + 37, FAINT)
        if row == 1 and col_i > 0:          # row 2 right to left
            s.line(x - 2, y + 37, x - 17, y + 37, FAINT)
    s.path("M1290,720 V741", FAINT)   # step 4 hands over to step 5, on the row below
    s.text(40, 846, "After step 8 sensor finishes what is left and sleeps until its next scheduled wake-up. "
                    "Then the cycle starts again.", 13, fill=MUT)

    # sensors silent
    s.section(884, "3", "When the sensors go silent", "a moving robot is never steered blind")
    chain = [("motion waits for the flag", "a new snapshot is ready"),
             ("no flag arrives within 50 ms", "five missed cycles in a row"),
             ("motion ends the move and brakes", "the robot stops"),
             ("it reports sensor lost,", "so the app shows its fault state")]
    for i, (l1, l2) in enumerate(chain):
        x = 40 + i * 360
        s.rect(x, 908, 330, 74, fill=RED_T, stroke=RED, rx=12)
        s.text(x + 165, 908 + 31, l1, 13, anchor="middle")
        s.text(x + 165, 908 + 50, l2, 13, fill=MUT, anchor="middle")
        if i < 3:
            s.line(x + 333, 945, x + 356, 945, RED)
    return s


# =====================================================================
# 1. Task table
# =====================================================================
def task_table() -> Svg:
    s = Svg(1320, 480)
    s.header("The three tasks",
             "How each task is set up, from the highest priority to the lowest. The values come from "
             "app_config.h and from what each task loop waits for.")
    x0, y0 = 40, 120
    cols = [0, 190, 280, 410, 530, 780, 1010]
    heads = ["Task", "Core", "Priority", "Stack", "Waits for", "Sends", "Receives"]
    rows = [
        ("motion", "motion", MOTION, 1, 10, 4096,
         ["the flag a new snapshot is ready;", "gives up after 50 ms"],
         ["its status to the app,", "motor power to the motors"],
         ["snapshots and the flag,", "move commands from the app"]),
        ("sensor", "sensor", BLUE, 1, 9, 4096,
         ["its own schedule:", "every 10 ms, on time"],
         ["the newest snapshot", "and the flag, to motion"],
         ["readings from the ToF, IMU", "and encoder drivers"]),
        ("app", "app", ORANGE, 0, 3, 8192,
         ["button presses, status changes", "and its own short delays"],
         ["move commands to motion,", "and the tunable parameters"],
         ["status and move results,", "the newest snapshot"]),
    ]
    s.parts.append('<clipPath id="tbl"><rect x="40" y="120" width="1240" height="302" rx="14"/></clipPath>')
    s.parts.append('<g clip-path="url(#tbl)">')
    s.rect(x0, y0, 1240, 302, fill=WHITE)
    s.rect(x0, y0, 1240, 44, fill=INK)
    for i, h in enumerate(heads):
        s.text(x0 + cols[i] + 14, y0 + 27, h, 13, "bold", WHITE)
    rh = 86
    for r, (name, icon, col, core, prio, stack, waits, sends, recvs) in enumerate(rows):
        y = y0 + 44 + r * rh
        if r % 2:
            s.rect(x0, y, 1240, rh, fill=PAPER)
        s.rect(x0, y, 5, rh, fill=col, rx=0)
        s.rect(x0 + 18, y + 28, 30, 30, fill=col, rx=8)
        s.icon(icon, x0 + 24, y + 34, 18, WHITE)
        s.text(x0 + 58, y + 49, name, 15.5, "bold")
        core_col, core_tint = (BLUE, BLUE_T) if core else (ORANGE, ORANGE_T)
        s.tag(x0 + cols[1] + 14, y + 43, f"core {core}", core_col, core_tint)
        px = x0 + cols[2] + 14
        s.text(px, y + 49, str(prio), 15.5, "bold")
        for k in range(10):
            s.rect(px + 26 + k * 8.5, y + 36, 6, 14, fill=col if k < prio else LINE, rx=2)
        sx = x0 + cols[3] + 14
        s.text(sx, y + 33, f"{stack} bytes", 13)
        s.rect(sx, y + 42, 110, 12, fill=LINE, rx=6)
        s.rect(sx, y + 42, 110 * stack / 8192, 12, fill=col, rx=6)
        for c, lines in ((cols[4], waits), (cols[5], sends), (cols[6], recvs)):
            s.lines(x0 + c + 14, y + 38, lines, 20, size=12.5)
    s.parts.append("</g>")
    s.rect(x0, y0, 1240, 302, fill="none", stroke=LINE, sw=1.5, rx=14)
    s.text(40, 452, "The idle task and the ESP-IDF system tasks also run on the robot. They are not shown here.",
           12.5, fill=FAINT)
    return s


# =====================================================================
# 2. Data flow
# =====================================================================
def data_flow() -> Svg:
    s = Svg(1440, 760)
    s.header("Who talks to whom, and through what",
             "The three tasks never touch each other's memory. Everything they exchange goes through "
             "app_ipc, the column in the middle.")

    s.card(30, 150, 180, 96, FAINT, "drivers", "Drivers", sub="ToF, IMU, encoders", fill=PAPER)
    s.card(310, 136, 200, 132, BLUE, "sensor", "sensor",
           ["core 1, priority 9", "gathers the readings", "100 times a second"])

    s.rect(610, 110, 280, 582, fill=VIOLET_T, stroke=VIOLET, dash="7 5", rx=16)
    s.text(750, 140, "app_ipc", 16.5, "bold", VIOLET, "middle")
    s.text(750, 159, "the only bridge", 12, fill=VIOLET, anchor="middle")
    items = [  # top, height, title, lines, fill, colour
        (180, 66, "Newest snapshot", ["holds one; the new one", "replaces the old one"], WHITE, VIOLET),
        (264, 56, "Flag", ["a new snapshot is ready"], WHITE, VIOLET),
        (358, 66, "Newest status", ["holds one, with the flag", "move done or move fault"], WHITE, VIOLET),
        (520, 66, "Move commands", ["a queue of four;", "every command is kept"], WHITE, VIOLET),
        (612, 76, "No locks anywhere", ["each item is written by one side", "and read by the other"], RED_T, RED),
    ]
    for y, h, title, rows, fill, col in items:
        ink = INK if fill == WHITE else col
        s.rect(630, y, 240, h, fill=fill, stroke=col, rx=10)
        s.text(750, y + 25, title, 13.5, "bold", ink, "middle")
        s.lines(750, y + 44, rows, 17, size=12, fill=MUT if fill == WHITE else col, anchor="middle")

    s.card(1080, 130, 300, 190, MOTION, "motion", "motion",
           ["core 1, priority 10", "steers the robot:", "one control step", "for every snapshot,",
            "sleeps until the next flag"], sw=2.5)
    s.card(1130, 350, 250, 76, BLUE, "motors", "Motors", sub="left and right wheels", fill=BLUE_T)
    s.card(1080, 470, 300, 150, ORANGE, "app", "app",
           ["core 0, priority 3", "decides where to go:", "menu, explore, speed run,", "tuner, fault"])
    s.card(1080, 644, 300, 76, ORANGE, "oled", "OLED and buttons",
           sub="draws the screen, polls the buttons", fill=ORANGE_T)

    # drivers -> sensor
    s.line(212, 198, 307, 198, FAINT)
    s.text(260, 185, "hands over", 12, fill=MUT, anchor="middle")
    s.text(260, 216, "the readings", 12, fill=MUT, anchor="middle")
    # sensor -> app_ipc
    s.line(512, 213, 629, 213, BLUE, sw=3)
    s.chip(570, 199, "writes", BLUE)
    s.line(512, 250, 629, 290, BLUE, sw=3)
    s.chip(570, 262, "raises", BLUE)
    # app_ipc -> motion
    s.line(888, 213, 1077, 213, BLUE, sw=3)
    s.chip(982, 199, "reads", BLUE)
    s.line(888, 290, 1077, 290, BLUE, sw=3)
    s.chip(982, 276, "wakes it", BLUE)
    # motion -> status, status -> app: two elbows in the gap, they never cross
    s.path("M1078,316 H980 V378 H891", BLUE, sw=3)
    s.chip(1024, 364, "reports", BLUE)
    s.path("M888,410 H1092 V466", BLUE, sw=3)
    s.chip(982, 430, "the app reads it", ORANGE)
    # app -> commands
    s.line(1077, 553, 891, 553, ORANGE, sw=3)
    s.chip(984, 539, "queues commands", ORANGE)
    # motion -> motors, app -> oled
    s.line(1255, 322, 1255, 347, FAINT)
    s.text(1269, 340, "sets the power", 12, fill=MUT)
    s.line(1230, 622, 1230, 641, FAINT)
    s.text(1244, 637, "draws, polls", 12, fill=MUT)

    # legend
    s.rect(30, 300, 480, 372, fill=PAPER, stroke=LINE, rx=14)
    s.text(54, 330, "How to read this", 15, "bold")
    for y, col, l1, l2 in (
            (362, BLUE, "Blue: the fast path. It runs 100 times", "a second, from the sensors to the motors."),
            (410, ORANGE, "Orange: the slow path. It runs when", "the user presses a button and a run starts.")):
        s.line(54, y, 110, y, col, sw=3)
        s.lines(124, y - 5, [l1, l2], 18, size=13)
    s.rect(60, 446, 24, 20, fill=WHITE, stroke=VIOLET, sw=1.5, rx=5, dash="4 3")
    s.lines(124, 453, ["Violet boxes live inside app_ipc.", "An arrow into one is a write; out of it, a read."],
            18, size=13)
    s.rect(54, 500, 432, 136, fill=WHITE, stroke=LINE, rx=10)
    s.rect(54, 500, 4, 136, fill=ORANGE)
    s.text(72, 527, "One bus is shared", 13.5, "bold")
    s.lines(72, 550, ["The OLED and the ToF sensors share one I2C", "bus. So while the robot moves, the app",
                      "redraws the screen at most every 100 ms."], 18, size=12.5, fill=MUT)
    return s


# =====================================================================
# 3. One cycle, as a sequence
# =====================================================================
def one_cycle() -> Svg:
    s = Svg(1440, 900)
    s.header("One cycle, in time order", "Time runs from top to bottom. This cycle repeats 100 times every second.")
    who = [(170, "Drivers", "driver code", FAINT, "drivers"),
           (420, "sensor", "task, priority 9", BLUE, "sensor"),
           (680, "app", "task, priority 3", ORANGE, "app"),
           (950, "app_ipc", "queues and flags", VIOLET, "ipc"),
           (1190, "motion", "task, priority 10", MOTION, "motion"),
           (1370, "Motors", "driver code", BLUE, "motors")]
    pos = {name: x for x, name, *_ in who}
    for x, name, sub, col, icon in who:
        s.line(x, 168, x, 874, LINE, sw=1.5, head=False, dash="5 5")
    for x, name, sub, col, icon in who:
        s.rect(x - 62, 96, 124, 40, fill=col, rx=12)
        s.icon(icon, x - 54, 107, 18, WHITE)
        s.text(x - 28, 121, name, 14, "bold", WHITE)
        s.text(x, 154, sub, 12, fill=MUT, anchor="middle")
    for name, y, h in (("Drivers", 228, 40), ("sensor", 215, 137), ("sensor", 805, 45), ("app", 172, 20),
                       ("app", 712, 20), ("app_ipc", 300, 400), ("motion", 410, 380)):
        col = next(c for _, n, _, c, _ in who if n == name)
        s.rect(pos[name] - 4, y, 8, h, fill=col, rx=4)

    def msg(y, a, b, label, col=MUT, sw=2.5, dash=None, tcol=INK):
        s.line(pos[a], y, pos[b], y, col, sw=sw, dash=dash)
        s.chip((pos[a] + pos[b]) / 2, y - 14, label, tcol, weight="bold" if tcol != MUT else "normal")

    def myself(who_name, y, label):
        x = pos[who_name]
        s.path(f"M{x},{y} h46 v26 h-38", MUT, sw=2)
        s.text(x + 58, y + 20, label, 13)

    msg(185, "app", "app_ipc", "queues a move command", ORANGE)
    s.text(815, 204, "at any time, not only in this cycle", 12, fill=FAINT, anchor="middle")
    msg(235, "sensor", "Drivers", "asks for the readings", FAINT, sw=2)
    msg(262, "Drivers", "sensor", "distances, heading, wheel turns", FAINT, sw=2, dash="6 4", tcol=MUT)
    msg(310, "sensor", "app_ipc", "replaces the old snapshot with the new one", BLUE, sw=3)
    msg(340, "sensor", "app_ipc", "raises the flag: a new snapshot is ready", BLUE, sw=3)
    s.rect(300, 362, 1110, 28, fill=RED_T, rx=6)
    s.text(855, 381, "motion has the higher priority, so it takes over from sensor at once",
           12.5, "bold", RED, "middle")
    msg(418, "app_ipc", "motion", "the flag wakes motion up", BLUE, sw=3)
    msg(458, "motion", "app_ipc", "takes in the waiting move commands")
    msg(485, "app_ipc", "motion", "gets them, or none", MUT, sw=2, dash="6 4", tcol=MUT)
    msg(530, "motion", "app_ipc", "reads the new snapshot", BLUE, sw=3)
    msg(557, "app_ipc", "motion", "gets the snapshot", BLUE, sw=2, dash="6 4", tcol=MUT)
    myself("motion", 585, "works out one control step")
    msg(650, "motion", "Motors", "sets the motor power", MUT, sw=2)
    msg(690, "motion", "app_ipc", "publishes its status", BLUE, sw=3)
    msg(715, "app_ipc", "app", "the app reads it when it is ready", ORANGE, sw=2, dash="6 4", tcol=MUT)
    myself("motion", 745, "sleeps until the next flag")
    s.rect(300, 792, 1110, 28, fill=PAPER, stroke=LINE, rx=6)
    s.text(855, 811, "sensor gets the core back and finishes its loop", 12.5, fill=MUT, anchor="middle")
    myself("sensor", 838, "sleeps until its next scheduled wake-up")
    return s


# =====================================================================
# 4. Timing
# =====================================================================
def timing() -> Svg:
    s = Svg(1400, 600)
    s.header("What runs when", "Illustrative timings, not measured on the robot. "
                               "The picture shows the order of events, not exact durations.", RED)
    x0, ms = 260, 50
    s.text(40, 112, "time in ms", 12, fill=MUT)
    for t in range(0, 21, 2):
        x = x0 + t * ms
        s.line(x, 120, x, 476, "#f1f1ee", sw=1, head=False)
        s.text(x, 112, str(t), 12, fill=MUT, anchor="middle")

    s.rect(40, 124, 1320, 210, fill=BLUE_T, stroke=BLUE, rx=14)
    s.text(60, 146, "CORE 1", 13, "bold", BLUE)
    s.text(60 + tw("CORE 1", 13, "bold") + 8, 146, "the control loop, every 10 ms", 13, fill=BLUE)
    for y, name, prio in ((156, "sensor", "priority 9"), (206, "motion", "priority 10"),
                          (256, "nothing to do", "idle")):
        s.rect(262, y, 996, 40, fill=WHITE, rx=6)
        s.text(60, y + 25, name, 13, "bold")
        s.text(60 + tw(name, 13, "bold") + 8, y + 25, prio, 12, fill=FAINT)
    for i, start in enumerate((260, 760)):
        s.line(start + 200, 124, start + 200, 334, RED, sw=1.5, head=False, dash="6 4")
        s.rect(start, 156, 200, 40, fill=BLUE, rx=6)
        s.text(start + 100, 181, "reads the sensors", 12.5, fill=WHITE, anchor="middle")
        s.rect(start + 275, 156, 25, 40, fill=BLUE_L, rx=6)
        if i == 0:
            s.text(start + 310, 181, "sensor finishes", 12, fill=MUT)
        s.rect(start + 200, 206, 75, 40, fill=MOTION, rx=6)
        s.text(start + 237.5, 231, "one step", 12, fill=WHITE, anchor="middle")
        s.rect(start + 300, 256, 200, 40, fill=WHITE, stroke=LINE, dash="5 4", rx=6)
        s.text(start + 400, 281, "the core rests", 12.5, fill=MUT, anchor="middle")
        s.text(start + 210, 146, "snapshot published: motion takes over" if i == 0 else "the same, 10 ms later",
               12.5, "bold", RED)

    s.rect(40, 350, 1320, 126, fill=ORANGE_T, stroke=ORANGE, rx=14)
    s.text(60, 372, "CORE 0", 13, "bold", ORANGE)
    s.text(60 + tw("CORE 0", 13, "bold") + 8, 372, "decisions and display, at their own pace", 13, fill=ORANGE)
    for y, name, rest in ((382, "app", "draws the screen, polls the buttons"),
                          (426, "other tasks", "from ESP-IDF")):
        s.rect(262, y, 996, 36, fill=WHITE, rx=6)
        s.text(60, y + 23, name, 13, "bold")
        s.text(60 + tw(name, 13, "bold") + 8, y + 23, rest, 12, fill=FAINT)
    for x, w in ((310, 75), (575, 85), (860, 50), (1110, 75)):
        s.rect(x, 382, w, 36, fill=ORANGE, rx=6)
    for x, w in ((400, 40), (970, 60), (1200, 40)):
        s.rect(x, 426, w, 36, fill="#ced4da", rx=6)

    s.text(40, 510, "How to read it", 13.5, "bold")
    s.lines(40, 532, [
        "Each dark bar is a task that has the core. On core 1 they follow one another: sensor reads, motion takes over, the core rests.",
        "The app works on core 0 at its own pace. It does not take time away from the control loop, which runs on the other core.",
        "Real numbers come from vTaskGetRunTimeStats() or from a trace recorded with SEGGER SystemView.",
    ], 20, size=13, fill=MUT)
    return s


# =====================================================================
# 5. States of the app task
# =====================================================================
def cubic(p0, p1, p2, p3, t):
    u = 1 - t
    return (u**3 * p0[0] + 3 * u * u * t * p1[0] + 3 * u * t * t * p2[0] + t**3 * p3[0],
            u**3 * p0[1] + 3 * u * u * t * p1[1] + 3 * u * t * t * p2[1] + t**3 * p3[1])


def states() -> Svg:
    s = Svg(1540, 730)
    s.header("The five states of the app task",
             "The app task is in exactly one state at a time. Each state runs until it says which state comes next.")
    lx0, lx1 = 120, 420          # state column
    mx0, mx1 = 660, 860          # menu
    fx0, fx1 = 1160, 1460        # fault
    sy = {"EXPLORE": 200, "TUNER": 340, "SPEED RUN": 520}
    fy = lambda top: top + 50    # vertical centre of a 100 px state box

    # to FAULT, drawn first so the boxes sit on top
    s.path(f"M{lx0 + 150},{sy['EXPLORE']} V118 H{fx0 + 150} V296", RED, sw=2.5)
    s.path(f"M{lx0 + 150},{sy['SPEED RUN'] + 100} V690 H1500 V350 H{fx1 + 4}", RED, sw=2.5)
    s.text(lx0 + 162, 166, "from EXPLORE", 12, fill=MUT)
    s.text(lx0 + 162, 664, "from SPEED RUN", 12, fill=MUT)
    s.chip(790, 118, "move fault, no path, or DEC", RED)
    s.chip(885, 690, "move fault, no path, or DEC", RED)
    # FAULT -> MENU
    s.line(fx0 - 2, 390, mx1 + 4, 390, RED, sw=2.5)
    s.chip((fx0 + mx1) / 2, 375, "any button", RED)
    # boot -> MENU
    s.circle(mx0 + 100, 236, 7, INK)
    s.line(mx0 + 100, 244, mx0 + 100, 296, INK, sw=2.5)
    s.text(mx0 + 116, 241, "boot, IMU calibrated", 12.5, fill=MUT)

    # MENU <-> states. solid: the menu starts the state; dashed: the state hands back.
    mxc = (mx0 + mx1) / 2
    pairs = {
        # state: (solid p0,p1,p2,p3), (dashed p0,p1,p2,p3)
        "EXPLORE": ((mx0, 332), (560, 332), (560, 220), (lx1 + 2, 220)),
        "TUNER": None,
        "SPEED RUN": ((mx0, 436), (560, 436), (560, 560), (lx1 + 2, 560)),
    }
    dashes = {
        "EXPLORE": ((lx1 + 2, 280), (560, 280), (560, 352), (mx0, 352)),
        "SPEED RUN": ((lx1 + 2, 600), (560, 600), (560, 462), (mx0, 462)),
    }
    for name, pts in pairs.items():
        if pts:
            (a, b, c, d) = pts
            s.path(f"M{a[0]},{a[1]} C{b[0]},{b[1]} {c[0]},{c[1]} {d[0]},{d[1]}", INK, sw=2.5)
    s.line(mx0 - 2, 384, lx1 + 4, 384, INK, sw=2.5)
    s.chip((mx0 + lx1) / 2, 369, "INC on that menu line", INK)
    s.line(lx1 + 2, 406, mx0 - 4, 406, INK, sw=2, dash="6 4")
    s.chip((mx0 + lx1) / 2, 422, "BOOT on the DUMP page", MUT, weight="normal")
    for name, (a, b, c, d) in dashes.items():
        s.path(f"M{a[0]},{a[1]} C{b[0]},{b[1]} {c[0]},{c[1]} {d[0]},{d[1]}", INK, sw=2, dash="6 4")

    # boxes
    for name, y in sy.items():
        s.rect(lx0, y, lx1 - lx0, 100, fill=WHITE, stroke=ORANGE, sw=2, rx=14, shadow=True)
        s.text((lx0 + lx1) / 2, y + 38, name, 17, "bold", anchor="middle")
    s.lines((lx0 + lx1) / 2, sy["EXPLORE"] + 62, ["drives cell by cell", "and builds the map of the maze"],
            18, size=12.5, fill=MUT, anchor="middle")
    s.lines((lx0 + lx1) / 2, sy["TUNER"] + 62, ["test runs for tuning", "the parameters"],
            18, size=12.5, fill=MUT, anchor="middle")
    s.lines((lx0 + lx1) / 2, sy["SPEED RUN"] + 62, ["follows the saved path", "with the fast speed profile"],
            18, size=12.5, fill=MUT, anchor="middle")
    s.rect(mx0, 300, mx1 - mx0, 180, fill=ORANGE, rx=90, shadow=True)
    s.text(mxc, 380, "MENU", 21, "bold", WHITE, "middle")
    s.text(mxc, 404, "waits for a button", 12.5, fill="#ffe8d1", anchor="middle")
    s.rect(fx0, 300, fx1 - fx0, 100, fill=RED_T, stroke=RED, sw=2.5, rx=14, shadow=True)
    s.text((fx0 + fx1) / 2, 330, "FAULT", 17, "bold", RED, "middle")
    s.lines((fx0 + fx1) / 2, 350, ["the motors are stopped,", "the reason is on the OLED",
                                   "the saved map is untouched"], 17, size=12.5, fill=MUT, anchor="middle")

    # legend
    s.rect(900, 440, 560, 236, fill=PAPER, stroke=LINE, rx=14)
    s.text(924, 468, "What each arrow means", 15, "bold")
    rows = [
        ("dot", "boot goes to MENU, once the IMU is calibrated"),
        ("solid", "MENU goes to a run state: INC pressed on that menu line"),
        ("dash", "EXPLORE goes back to MENU: goal reached, map saved"),
        ("dash", "TUNER goes back to MENU: BOOT pressed on the DUMP page"),
        ("dash", "SPEED RUN goes back to MENU: run done, or no maze saved"),
        ("red", "EXPLORE or SPEED RUN go to FAULT: move fault, no path, or DEC"),
        ("red", "FAULT goes back to MENU: any button"),
    ]
    for i, (kind, label) in enumerate(rows):
        y = 496 + i * 24
        if kind == "dot":
            s.circle(934, y - 4, 5, INK)
        elif kind == "red":
            s.line(924, y - 4, 962, y - 4, RED, sw=2.5)
        else:
            s.line(924, y - 4, 962, y - 4, INK, sw=2.5, dash="6 4" if kind == "dash" else None)
        s.text(976, y, label, 12.5)
    return s


PAGES = [
    ("01-task-table", "task_table", DIAGRAMS),
    ("02-data-flow", "data_flow", DIAGRAMS),
    ("03-one-cycle", "one_cycle", DIAGRAMS),
    ("04-timing", "timing", DIAGRAMS),
    ("05-app-states", "states", DIAGRAMS),
    ("system-overview", "overview", DOCS),
]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--png", action="store_true", help="also write a PNG next to each SVG (needs cairosvg)")
    args = ap.parse_args()
    png = None
    if args.png:
        try:
            import cairosvg
            png = cairosvg.svg2png
        except ImportError:
            ap.error("--png needs the cairosvg package")
    for name, fn, folder in PAGES:
        svg = globals()[fn]().render()
        path = os.path.join(folder, name + ".svg")
        with open(path, "w", encoding="utf-8") as f:
            f.write(svg)
        if png:
            png(bytestring=svg.encode("utf-8"), write_to=os.path.join(folder, name + ".png"))
        print("wrote", os.path.relpath(path, os.getcwd()))


if __name__ == "__main__":
    main()
