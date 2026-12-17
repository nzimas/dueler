#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Dueler's logo: two D-shaped halves facing each other and overlapping, the two paths of the firmware
dwelling in one field and duelling in it. The left one is one unbroken line (the drones, sustained), the
right one is broken into bursts (the circuits, discharging), and where they overlap the field is solid:
the sound they make together. Beside it "DUELER" in thin, widely set monoline capitals on one stroke grid
(no font needed). Writes assets/logo/*.svg.

  tools/gen_logo.py
"""
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "assets" / "logo"

# The halves on a 100 x 100 field: flat sides at the edges, bowls reaching past the middle.
EDGE, TOP, BOT, REACH = 6.0, 9.0, 91.0, 60.0
# The circuit half's bursts: irregular on purpose (no beat in them), long enough to read at favicon size.
BURSTS = "15 2.4 3 5.5 7.5 2.4 1.6 7 19 2.4 4.5 4 10 3 2 6 6 2.4"


def halves(s=1.0, x0=0.0, y0=0.0):
    def X(v): return x0 + v * s
    def Y(v): return y0 + v * s
    rx, ry = (REACH - EDGE) * s, (BOT - TOP) / 2 * s
    left = f"M{X(EDGE):.2f} {Y(TOP):.2f} A{rx:.2f} {ry:.2f} 0 0 1 {X(EDGE):.2f} {Y(BOT):.2f} Z"
    right = (f"M{X(100 - EDGE):.2f} {Y(TOP):.2f} A{rx:.2f} {ry:.2f} 0 0 0 {X(100 - EDGE):.2f} {Y(BOT):.2f} Z")
    return left, right


def emblem(fg, s=1.0, x0=0.0, y0=0.0, uid="e"):
    left, right = halves(s, x0, y0)
    sw = 3.2 * s
    dash = " ".join(f"{float(v) * s:.2f}" for v in BURSTS.split())
    return "\n".join([
        f'<clipPath id="{uid}-r"><path d="{right}"/></clipPath>',
        # the overlap, solid
        f'<path d="{left}" fill="{fg}" clip-path="url(#{uid}-r)"/>',
        # the drone half: one line
        f'<path d="{left}" fill="none" stroke="{fg}" stroke-width="{sw:.2f}" stroke-linejoin="miter"/>',
        # the circuit half: bursts
        f'<path d="{right}" fill="none" stroke="{fg}" stroke-width="{sw:.2f}" stroke-linejoin="miter" '
        f'stroke-dasharray="{dash}"/>',
    ])


# Monoline capitals on a 0..W x 0..H grid (y down), as path data. Stroke SW, set wide (TRACKING).
H, SW = 20.0, 1.9
GLYPH = {
    "D": (14.5, "M1 1 L6.5 1 A7.5 9 0 0 1 6.5 19 L1 19 Z"),
    "U": (14.5, "M1 0 L1 11.5 A6.25 7.5 0 0 0 13.5 11.5 L13.5 0"),
    "E": (11.5, "M11.5 1 L1 1 L1 19 L11.5 19 M1 10 L9.5 10"),
    "L": (11, "M1 0 L1 19 L11 19"),
    "R": (13, "M1 20 L1 1 L6.5 1 A5 5 0 0 1 6.5 11 L1 11 M6 11 L12.5 20"),
}
TRACKING = 7.5


def word(text, fg, x0, y0, s):
    out, x = [], x0
    for ch in text:
        w, d = GLYPH[ch]
        out.append(f'<path transform="translate({x:.2f} {y0:.2f}) scale({s:.3f})" d="{d}" fill="none" stroke="{fg}" '
                   f'stroke-width="{SW:.2f}" stroke-linecap="butt" stroke-linejoin="miter"/>')
        x += (w + TRACKING) * s
    return "\n".join(out), x - TRACKING * s


def svg(w, h, body, bg=None):
    back = f'<rect width="{w:.0f}" height="{h:.0f}" fill="{bg}"/>' if bg else ""
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w:.0f} {h:.0f}" width="{w:.0f}" height="{h:.0f}">'
            f'{back}\n{body}\n</svg>\n')


def logotype(fg):
    """The emblem, then DUELER on one line, centred on it."""
    s = 1.45
    words, wd = word("DUELER", fg, 124, 50 - H * s / 2, s)
    return svg(wd + 3, 100, emblem(fg, uid="l") + "\n" + words)


def stacked(fg):
    """The emblem above DUELER (the README's header)."""
    s = 1.6
    _, wd = word("DUELER", fg, 0, 0, s)
    width = max(wd, 150) + 4
    e = emblem(fg, 1.5, (width - 150) / 2, 0, uid="s")
    words, _ = word("DUELER", fg, (width - wd) / 2, 182, s)
    return svg(width, 182 + H * s + 3, e + "\n" + words)


def icon(fg, back=None):
    return svg(100, 100, emblem(fg, uid="i"), back)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    files = {
        "dueler-logotype-white.svg": logotype("#ffffff"),
        "dueler-logotype-black.svg": logotype("#000000"),
        "dueler-stacked-white.svg": stacked("#ffffff"),
        "dueler-stacked-black.svg": stacked("#000000"),
        "dueler-icon-white.svg": icon("#ffffff"),
        "dueler-icon-black.svg": icon("#000000"),
        "dueler-icon-on-black.svg": icon("#ffffff", "#000"),
    }
    for n, t in files.items():
        (OUT / n).write_text(t)
    print("logo:", ", ".join(files))
