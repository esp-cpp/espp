#!/usr/bin/env python3
"""Makes a font for espp::render2d, of any size, as a header for C++.

The letters are drawn here, as strokes: they belong to espp and have its license. It takes nothing
but Python itself.

    python make_font.py --height 20 --name kFont20 --output font20.hpp
    python make_font.py --height 64 --letters 0123456789: --name kClock --png clock.png -o clock.hpp

It has all of ASCII, some signs, and the letters with accents of many languages, such as German,
French (but not æ and œ), Spanish, Italian, Portuguese and Swedish: see STROKES and MARKS. What it
writes is the same on every computer.
"""

import argparse
import math
import re
import struct
import sys
import unicodedata
import zlib

# --------------------------------------------------------------------------------------------------
# The letters. Each is some strokes, with ';' between them, and a stroke is points "x,y" that lines
# go through, or "x,y,r" for a corner that is round with that radius. 'z' closes it. "*x,y" is a
# dot that stands on that height.
#
# y goes up from the line that the letters stand on: capitals are 14 high and small letters 10.
CAPITAL, SMALL = 14.0, 10.0
ABOVE, BELOW = 17.0, 5.0  # how far a line of text reaches from there
LOW = (0.86, 0.82, 0.78, 0.74)  # how high a capital can be with an accent over it, the best one first

STROKES = {
    "!": "0,14 0,5.6; *0,0",
    '"': "0,14 0,10.4; 4.6,14 4.6,10.4",
    "#": "3.4,13 2,1; 7.8,13 6.4,1; 0.4,9.2 9.6,9.2; 0,4.8 9.2,4.8",
    "$": "8,10.8 8,13,3 0,13,3.2 0,7,3 8.3,7,3.2 8.3,1,3.2 0,1,3 0,3.2; 4.1,15.6 4.1,-1.6",
    "%": "0,14,2.1 4.2,14,2.1 4.2,7.8,2.1 0,7.8,2.1 z; 8,6.2,2.1 12.2,6.2,2.1 12.2,0,2.1 8,0,2.1 z;"
    "10.2,14 2,0",
    "&": "9.8,0 1.2,9.6,2 1.2,14,3 7,14,2.8 7,9.4,2.4 0,5.6,2.4 0,0,3.4 8.6,0,5 8.6,5.8",
    "'": "0,14 0,10.4",
    "(": "3,16 0,11.5,8 0,0.5,8 3,-4",
    ")": "0,16 3,11.5,8 3,0.5,8 0,-4",
    "*": "3.4,14 3.4,6.8; 0.2,12.2 6.6,8.6; 6.6,12.2 0.2,8.6",
    "+": "0,6 8,6; 4,10 4,2",
    ",": "0.9,0.9 0,-2.6",
    "-": "0,5.6 4.6,5.6",
    ".": "*0,0",
    "/": "0,-1.6 6,15.6",
    "0": "0,14,4.2 8.4,14,4.2 8.4,0,4.2 0,0,4.2 z",
    "1": "0.8,11.2 4.8,14 4.8,0",
    "2": "0.2,10.6 0.2,14,3.7 8.1,14,3.8 8.1,8.4,3 0,0 8.6,0",
    "3": "0.2,11.4 0.2,14,3.4 8,14,3.4 8,7.4,3.2 3.6,7.4; 3.6,7.4 8.4,7.4,3.6 8.4,0,3.7 0,0,3.6 0,2.8",
    "4": "6.4,0 6.4,14 0,3.8 9,3.8",
    "5": "7.8,14 0.8,14 0.8,8.6 8.4,8.6,4.1 8.4,0,4.2 0,0,3.8 0,3.2",
    "6": "7.8,11.7 7.8,14,3.6 0,14,4.2 0,0,4.2 8.4,0,4.2 8.4,8.4,4 0,8.4,3.8 0,4.5",
    "7": "0,14 8.4,14 3,0",
    "8": "0.4,14,3.3 8,14,3.3 8,7.4,3.2 0.4,7.4,3.2 z; 0,7.4,3.6 8.4,7.4,3.6 8.4,0,3.7 0,0,3.7 z",
    "9": "0.6,2.3 0.6,0,3.6 8.4,0,4.2 8.4,14,4.2 0,14,4.2 0,5.6,4 8.4,5.6,3.8 8.4,9.5",
    ":": "*0,8; *0,0",
    ";": "*0.9,8; 0.9,0.9 0,-2.6",
    "<": "7.6,11 0,6 7.6,1",
    "=": "0,8.8 8,8.8; 0,3.4 8,3.4",
    ">": "0,11 7.6,6 0,1",
    "?": "0,10.8 0,14,3.4 7.4,14,3.6 7.4,8.8,2.6 3.7,7.4,1.6 3.7,5.6; *3.7,0",
    "@": "10.8,-2.6 0,-2.6,5.6 0,13,5.8 13,13,5.8 13,2.6,2.2 9.4,2.6,1.6 9.4,9;"
    "3.8,9,2.7 9.4,9,2.7 9.4,2.6,2.7 3.8,2.6,2.7 z",
    "A": "0,0 5,14 10,0; 2,4.4 8,4.4",
    "B": "0,7.4 0,14 7.8,14,3.3 7.8,7.4,3.2 0,7.4; 0,7.4 8.6,7.4,3.6 8.6,0,3.7 0,0 z",
    "C": "8.8,10.2 8.8,14,4.2 0,14,4.4 0,0,4.4 8.8,0,4.2 8.8,3.8",
    "D": "0,0 0,14 9,14,5.4 9,0,5.4 z",
    "E": "7.6,14 0,14 0,0 7.8,0; 0,7.2 6.8,7.2",
    "F": "7.6,14 0,14 0,0; 0,6.8 6.8,6.8",
    "G": "8.8,10.4 8.8,14,4.2 0,14,4.4 0,0,4.4 9,0,4.4 9,6.6 5.2,6.6",
    "H": "0,0 0,14; 9.2,0 9.2,14; 0,7.2 9.2,7.2",
    "I": "0,0 0,14",
    "J": "5.8,14 5.8,0,3.6 0,0,3 0,3.4",
    "K": "0,0 0,14; 8.4,14 0,5 0,4; 4.2,9.5 3.1,8.32 8.8,0",
    "L": "0,14 0,0 7.4,0",
    "M": "0,0 0,14 5.6,4.6 11.2,14 11.2,0",
    "N": "0,0 0,14 9.2,0 9.2,14",
    "O": "0,14,4.7 9.6,14,4.7 9.6,0,4.7 0,0,4.7 z",
    "P": "0,0 0,14 8.4,14,3.9 8.4,6.2,3.9 0,6.2",
    "Q": "0,14,4.7 9.6,14,4.7 9.6,0,4.7 0,0,4.7 z; 5.8,4 10.2,-1.2",
    "R": "0,0 0,14 8.4,14,3.9 8.4,6.2,3.9 0,6.2; 4.6,6.2 8.8,0",
    "S": "8.2,10.8 8.2,14,3.5 0,14,3.6 0,7.3,3.3 8.5,7.3,3.4 8.5,0,3.6 0,0,3.5 0,3.2",
    "T": "0,14 9.4,14; 4.7,14 4.7,0",
    "U": "0,14 0,0,4.4 9,0,4.4 9,14",
    "V": "0,14 4.9,0 9.8,14",
    "W": "0,14 3.4,0 6.8,12 10.2,0 13.6,14",
    "X": "0,14 9.2,0; 9.2,14 0,0",
    "Y": "0,14 4.8,6.4 9.6,14; 4.8,6.4 4.8,0",
    "Z": "0,14 8.6,14 0,0 8.8,0",
    "[": "3,16 0,16 0,-4 3,-4",
    "\\": "0,15.6 6,-1.6",
    "]": "0,16 3,16 3,-4 0,-4",
    "^": "0,8.8 3.6,14 7.2,8.8",
    "_": "0,-2.6 8,-2.6",
    "`": "0,14.4 2.4,12",
    "a": "0.5,8.8 0.5,10,2 7,10,3.1 7,0; 7,5.8 0,5.8,2.8 0,0,2.8 7,0,2.6 7,3.4",
    "b": "0,14 0,0; 0,10,3.7 7.6,10,3.7 7.6,0,3.7 0,0,3.7 z",
    "c": "7,7.2 7,10,3.4 0,10,3.7 0,0,3.7 7,0,3.4 7,2.8",
    "d": "7.6,14 7.6,0; 0,10,3.7 7.6,10,3.7 7.6,0,3.7 0,0,3.7 z",
    "e": "0,5 7.6,5 7.6,10,3.7 0,10,3.7 0,0,3.7 7.3,0,3.4 7.3,1.2",
    "f": "4.8,14 1.7,14,2.8 1.7,0; 0,10 4.6,10",
    "g": "7.6,10 7.6,-4,3.5 0.6,-4,3; 0,10,3.7 7.6,10,3.7 7.6,0,3.7 0,0,3.7 z",
    "h": "0,14 0,0; 0,6 0,10,3.6 7.2,10,3.5 7.2,0",
    "i": "0,10 0,0; *0,13",
    "j": "2,10 2,-4,2.8 -0.6,-4; *2,13",
    "k": "0,14 0,0; 6.6,10 0,3.6 0,3; 3.6,7.09 2.5,6.02 7,0",
    "l": "0,14 0,0,2.4 2.4,0",
    "m": "0,10 0,0; 0,6 0,10,3 5.6,10,3 5.6,0; 5.6,6 5.6,10,3 11.2,10,3 11.2,0",
    "n": "0,10 0,0; 0,6 0,10,3.6 7.2,10,3.5 7.2,0",
    "o": "0,10,3.8 7.8,10,3.8 7.8,0,3.8 0,0,3.8 z",
    "p": "0,10 0,-4; 0,10,3.7 7.6,10,3.7 7.6,0,3.7 0,0,3.7 z",
    "q": "7.6,10 7.6,-4; 0,10,3.7 7.6,10,3.7 7.6,0,3.7 0,0,3.7 z",
    "r": "0,10 0,0; 0,5.8 0,10,3.6 4.4,10",
    "s": "6.6,8.8 6.6,10,2.4 0,10,2.5 0,5.2,2.3 6.8,5.2,2.4 6.8,0,2.6 0,0,2.5 0,1.2",
    "t": "1.7,13.4 1.7,0,2.7 4.8,0; 0,10 4.6,10",
    "u": "0,10 0,0,3.5 7.2,0,3.6 7.2,4; 7.2,10 7.2,0",
    "v": "0,10 3.9,0 7.8,10",
    "w": "0,10 2.9,0 5.8,8.6 8.7,0 11.6,10",
    "x": "0,10 7.2,0; 7.2,10 0,0",
    "y": "0,10 3.9,0 3.12,-2; 7.8,10 2.34,-4",
    "z": "0,10 6.8,10 0,0 7,0",
    "{": "4,16 1.8,16,2.2 1.8,6,2.2 0,6; 0,6 1.8,6,2.2 1.8,-4,2.2 4,-4",
    "|": "0,16 0,-4",
    "}": "0,16 2.2,16,2.2 2.2,6,2.2 4,6; 4,6 2.2,6,2.2 2.2,-4,2.2 0,-4",
    "~": "0,4.6 0,7.4,2.1 4.2,7.4,2.1 4.2,4.6,2.1 8.4,4.6,2.1 8.4,7.4",
    "¡": "0,4.4 0,-4; *0,8",
    "¿": "7.4,-0.8 7.4,-4,3.4 0,-4,3.6 0,1.2,2.6 3.7,2.6,1.6 3.7,4.4; *3.7,8",
    "°": "0,14,2.2 4.4,14,2.2 4.4,9.6,2.2 0,9.6,2.2 z",
    "±": "0,8.4 8,8.4; 4,12.2 4,4.6; 0,0 8,0",
    "²": "0.2,12.4 0.2,14,1.9 4.2,14,2 4.2,11.2,1.4 0,7.4 4.6,7.4",
    "³": "0.2,14 4.4,14 2.2,11.4; 2.2,11.4 4.6,11.4,2 4.6,7.4,2 0,7.4",
    "µ": "0,10 0,-4; 0,4 0,0,3.5 7.2,0,3.6 7.2,4; 7.2,10 7.2,0",
    "·": "*0,5",
    "×": "0.4,9.6 7.6,2.4; 7.6,9.6 0.4,2.4",
    "÷": "0,6 8,6; *4,9.2; *4,1.4",
    "ß": "0,0 0,14,3.9 7,14,3.6 7,8,2.9 3.8,8; 3.8,8 7.8,8,3.6 7.8,0,3.8 3.2,0",
    "€": "9,11.6 9,14,3.6 1.4,14,4.4 1.4,0,4.4 9,0,3.6 9,2.4; 0,8.6 6.8,8.6; 0,5.4 6.8,5.4",
    "Ω": "0,0 3.4,0 3.4,2 0,5,3 0,14,4.7 9.8,14,4.7 9.8,5,3 6.4,2 6.4,0 9.8,0",
    "–": "0,5.6 8,5.6",
    "←": "10.6,6 0,6; 4.4,10.4 0,6 4.4,1.6",
    "↑": "4.4,0.6 4.4,12.4; 0,8 4.4,12.4 8.8,8",
    "→": "0,6 10.6,6; 6.2,10.4 10.6,6 6.2,1.6",
    "↓": "4.4,12.4 4.4,0.6; 0,5 4.4,0.6 8.8,5",
}
# What stands over or under a letter, from its middle and from the height of small letters
MARKS = {
    "\u0300": "-1.6,4.6 0.6,2.2",  # grave
    "\u0301": "1.6,4.6 -0.6,2.2",  # acute
    "\u0302": "-2.4,2.2 0,4.4 2.4,2.2",  # circumflex
    "\u0303": "-3,2.4 -3,4.2,1.4 0,4.2,1.4 0,2.6,1.4 3,2.6,1.4 3,4.4",  # tilde
    "\u0308": "*-2.3,3; *2.3,3",  # two dots
    "\u030a": "-1.5,5,1.5 1.5,5,1.5 1.5,2.2,1.5 -1.5,2.2,1.5 z",  # ring
    "\u030c": "-2.4,4.4 0,2.2 2.4,4.4",  # caron
    "\u0327": "0.4,-10 0.4,-13.4,1.2 -1.4,-13.4",  # cedilla
}
ASCII = "".join(chr(code) for code in range(32, 127))
MORE = "°±²³µ·×÷Ω–←↑→↓"


def strokes_of(letter, low=LOW[0]):
    """The strokes of a letter, and of what stands over it: (points, whether it is closed, or None
    for a dot)."""

    def read(text, right=0.0, up=0.0, tall=1.0):
        found = []
        for part in text.split(";"):
            words = part.split()
            if words[0][0] == "*":
                x, y = map(float, words[0][1:].split(","))
                found.append((((x + right, y * tall + up, 0.0),), None))
                continue
            is_closed = words[-1] == "z"
            points = []
            for word in words[: -1 if is_closed else None]:
                x, y, *r = map(float, word.split(","))
                points.append((x + right, y * tall + up, r[0] if r else 0.0))
            found.append((tuple(points), is_closed))
        return found

    if letter in "  ":
        return [], []
    if letter in STROKES:
        return read(STROKES[letter]), []
    base, *marks = unicodedata.normalize("NFD", letter)
    # (there is no room for two marks, nor for one over what is as high as a capital already)
    above = [mark for mark in marks if mark != "\u0327"]
    is_known = base in STROKES and marks and all(mark in MARKS for mark in marks)
    if not is_known or len(above) > 1 or (above and base in "bdfhklt"):
        raise SystemExit(f"make_font: there are no strokes for {letter!r} (U+{ord(letter):04X})")
    # a capital is less high then, so that what is over it is still in its line of text
    is_low = base.isupper() and any(mark != "\u0327" for mark in marks)
    found = read(STROKES[base], tall=low if is_low else 1.0)
    if base in "ij":
        found = [stroke for stroke in found if stroke[1] is not None]  # without its own dot
    middle = 0.5 * sum(f(p[0] for points, _ in found for p in points) for f in (min, max))
    over = []
    for mark in marks:
        if mark in above:
            up, tall = (low * CAPITAL + 0.4, 0.8) if is_low else (SMALL, 1.0)
            over = read(MARKS[mark], middle, up, tall)
        else:
            found += read(MARKS[mark], middle, SMALL)
    return found, over


# --------------------------------------------------------------------------------------------------
# From strokes to pixels
MARGIN = 2  # how much further than a line can reach there are pixels round it


def nearest(value):
    """The nearest whole number. What is between two goes up, also where it is a little less."""
    return math.floor(value + 0.5 + 1e-6)


def fitted(places, scale, weight):
    """Where lines go so that their outer edges are between two pixels: they are sharp then."""
    if not places:
        return lambda at: at * scale
    places = sorted(places)
    half = 0.5 * weight
    found = []
    for place in places:
        at = place * scale
        if len(places) > 1 and place == places[-1]:
            at = nearest(at + half) - half
        else:
            at = nearest(at - half) + half
        if found:  # two lines do not become one
            at = max(at, found[-1] + min(weight + 1.0, (place - places[len(found) - 1]) * scale))
        found.append(at)

    def fit(at):
        if at <= places[0]:
            return found[0] + (at - places[0]) * scale
        for i in range(1, len(places)):
            if at <= places[i]:
                part = (at - places[i - 1]) / (places[i] - places[i - 1])
                return found[i - 1] + part * (found[i] - found[i - 1])
        return found[-1] + (at - places[-1]) * scale

    return fit


def end_of(path, i, way, is_closed):
    """How a line ends at a point of its path: 'round', 'square', or 'up' or 'down' if it is slanted
    and ends level, on that side."""
    count = len(path)
    i %= count
    x, y, is_sharp = path[i]
    is_last = not is_closed and i in (0, count - 1)
    others = [path[(i - way) % count]] if is_last else [path[i - 1], path[(i + 1) % count]]
    if is_sharp and all(abs(o[0] - x) < 1e-6 or abs(o[1] - y) < 1e-6 for o in others):
        return "square"
    if is_last and abs(others[0][1] - y) > 0.8 * abs(others[0][0] - x):
        return "up" if y > others[0][1] else "down"
    return "round"


def lines_of(points, is_closed):
    """Lines along a stroke, whose round corners are made of short ones: (from, to, ends)."""
    count = len(points)
    path = []  # (x, y, whether it is a corner that is not round)
    for i, (x, y, r) in enumerate(points):
        if r <= 0 or (not is_closed and i in (0, count - 1)):
            path.append((x, y, True))
            continue
        (ax, ay, ar), (bx, by, br) = points[i - 1], points[(i + 1) % count]
        a, b = math.hypot(ax - x, ay - y), math.hypot(bx - x, by - y)
        ux, uy, vx, vy = (ax - x) / a, (ay - y) / a, (bx - x) / b, (by - y) / b
        angle = math.acos(max(-1.0, min(1.0, ux * vx + uy * vy)))
        if math.pi - angle < 1e-3:
            path.append((x, y, False))
            continue
        # how much of each of its two lines it takes: both of its neighbors may want some
        away = r / math.tan(0.5 * angle)
        away = min(away, a * (r / (r + ar) if ar else 1.0), b * (r / (r + br) if br else 1.0))
        r = away * math.tan(0.5 * angle)
        middle = r / math.sin(0.5 * angle)
        mx, my = ux + vx, uy + vy
        size = math.hypot(mx, my)
        cx, cy = x + mx / size * middle, y + my / size * middle
        start = math.atan2(y + uy * away - cy, x + ux * away - cx)
        sweep = math.atan2(y + vy * away - cy, x + vx * away - cx) - start
        sweep = (sweep + math.pi) % (2 * math.pi) - math.pi
        steps = max(4, math.ceil(abs(sweep) * math.sqrt(r) * 4))
        for step in range(steps + 1):
            turn = start + sweep * step / steps
            path.append((cx + r * math.cos(turn), cy + r * math.sin(turn), False))
    found = []
    for i in range(len(path) if is_closed else len(path) - 1):
        a, b = path[i], path[(i + 1) % len(path)]
        if math.hypot(a[0] - b[0], a[1] - b[1]) < 1e-6:
            continue

        found.append((a[:2], b[:2], end_of(path, i, -1, is_closed), end_of(path, i + 1, 1, is_closed)))
    return found


def cover(rows, low_x, high_y, lines, half):
    """Note how much of each pixel the lines cover, 0 to 1. The first pixel is at low_x, and the first
    row is below high_y."""
    width, height, beyond_it = len(rows[0]), len(rows), 3 * half + MARGIN
    reach = beyond_it + half + 1
    for (ax, ay), (bx, by), end_a, end_b in lines:
        dx, dy = bx - ax, by - ay
        size = math.hypot(dx, dy)
        ux, uy = dx / size, dy / size
        columns = range(max(0, math.floor(min(ax, bx) - reach) - low_x),
                        min(width, math.ceil(max(ax, bx) + reach) - low_x))
        for number in range(max(0, high_y - math.ceil(max(ay, by) + reach)),
                            min(height, high_y - math.floor(min(ay, by) - reach))):
            row, y = rows[number], high_y - number - 0.5
            for column in columns:
                x = low_x + column + 0.5
                along, across = (x - ax) * ux + (y - ay) * uy, abs((y - ay) * ux - (x - ax) * uy)
                if across > half + 0.5 or along < -beyond_it or along > size + beyond_it:
                    continue
                part = half - across + 0.5
                for beyond, end, end_y in ((-along, end_a, ay), (along - size, end_b, by)):
                    if end == "round" and beyond > 0:
                        part = min(part, half - math.hypot(beyond, across) + 0.5)
                    elif end == "square":
                        part = min(part, half - beyond + 0.5)
                    elif end in ("up", "down"):
                        part = min(part, half - (y - end_y if end == "up" else end_y - y) + 0.5)
                row[column] = max(row[column], min(1.0, part))


class Glyph:
    """The pixels of a letter, 0 to `most`, and where they are."""

    def __init__(self, letter, height, weight, most):
        scale = height / (ABOVE + BELOW)
        self.letter, self.rows, self.left, self.top, self.advance = letter, [], 0, 0, 0
        base = nearest(ABOVE * scale)
        half, r = 0.5 * weight, 0.2 * weight
        for low in LOW:
            strokes, over = strokes_of(letter, low)
            if not strokes:
                self.advance = nearest(5.2 * scale)
                return
            lines, dots = self._placed(strokes, scale, weight)
            if not over:
                break
            # there is a pixel at least between it and the letter, and two lines at least for it
            top = nearest(max(max(a[1], b[1]) for a, b, *_ in lines) + half) + 1
            if base - top >= 2 or low == LOW[-1]:
                more, points = self._placed(over, scale, weight)
                bottom = min([min(a[1], b[1]) - half for a, b, *_ in more] + [d[1] for d in points])
                up = max(0.0, top - bottom)
                lines += [((ax, ay + up), (bx, by + up), *ends) for (ax, ay), (bx, by), *ends in more]
                dots += [(left, low + up, right, high + up) for left, low, right, high in points]
                break
        places = [p for line in lines for p in line[:2]] + [p for d in dots for p in (d[:2], d[2:])]
        # (one that is slanted and ends level reaches up to 2.85 times half of its width beyond its end)
        low_x = math.floor(min(p[0] for p in places) - 3 * half) - MARGIN
        high_x = math.ceil(max(p[0] for p in places) + 3 * half) + MARGIN
        # (what is not in its line of text is left out)
        rows = [[0.0] * (high_x - low_x) for _ in range(height)]
        cover(rows, low_x, base, lines, half)
        for left, bottom, right, top in dots:  # squares whose corners are a little round
            for number, row in enumerate(rows):
                y = base - number - 0.5
                up = max(bottom - y, y - top) + r
                if up > r + 1:
                    continue
                for column, part in enumerate(row):
                    x = low_x + column + 0.5
                    across = max(left - x, x - right) + r
                    out = math.hypot(max(across, 0), max(up, 0)) + min(max(across, up), 0) - r
                    row[column] = max(part, min(1.0, 0.5 - out))
        rows = [[nearest(part * most) for part in row] for row in rows]
        # without the empty pixels round it
        kept = [i for i, row in enumerate(rows) if any(row)]
        columns = [i for i in range(len(rows[0])) if any(row[i] for row in rows)]
        self.top = kept[0]
        self.rows = [row[columns[0] : columns[-1] + 1] for row in rows[kept[0] : kept[-1] + 1]]
        # The room beside it: less where it is round or slanted, as that seems to be further away
        reach = max(1, nearest(0.12 * CAPITAL * scale))
        near = [sum(max(r[:reach]) * 2 > most for r in side) / len(side)
                for side in (self.rows, [row[::-1] for row in self.rows])]
        self.left, after = (max(1, nearest((0.35 + 1.15 * part) * scale)) for part in near)
        self.advance = self.left + len(self.rows[0]) + after

    @staticmethod
    def _placed(strokes, scale, weight):
        """Its lines and its dots, in pixels from where the letter begins."""
        upright, level = set(), set()
        for points, is_closed in strokes:
            for i in range(len(points) if is_closed else len(points) - 1):
                a, b = points[i], points[(i + 1) % len(points)]
                if a[0] == b[0]:
                    upright.add(a[0])
                elif a[1] == b[1]:
                    level.add(a[1])
            # small letters are as high as each other, whether or not they have a level line there
            level.update(p[1] for p in points if p[1] in (0.0, SMALL, CAPITAL, *(low * CAPITAL for low in LOW)))
        fit_x, fit_y = fitted(upright, scale, weight), fitted(level, scale, weight)
        lines, dots, before = [], [], None
        for points, is_closed in strokes:
            if is_closed is None:
                side = max(1.25 * weight, nearest(1.25 * weight))
                left = nearest(fit_x(points[0][0]) - 0.5 * side)
                if dots and points[0][1] == before:  # two that are next to each other
                    left = max(left, nearest(dots[-1][2]) + 1)
                before = points[0][1]
                bottom = nearest(points[0][1] * scale - 0.5 * weight)
                # there is a pixel at least between it and what is below it
                below = [fit_y(p[1]) for others, how in strokes if how is not None
                         for p in others if p[1] < points[0][1]]
                if below:
                    bottom = max(bottom, nearest(max(below) + 0.5 * weight) + 1)
                dots.append((left, bottom, left + side, bottom + side))
            else:
                path = [[fit_x(x), fit_y(y), r * scale] for x, y, r in points]
                if not is_closed:  # the ends of upright and level lines are sharp as well
                    for end, near in ((path[0], path[1]), (path[-1], path[-2])):
                        for i in (0, 1):
                            if end[1 - i] == near[1 - i]:
                                half = math.copysign(0.5 * weight, end[i] - near[i])
                                sharp = nearest(end[i] + half) - half
                                if (sharp - near[i]) * half > 1e-6:  # (it is still a line)
                                    end[i] = sharp
                lines += lines_of(path, is_closed)
        return lines, dots


def make(letters, height, weight, bits):
    """The glyphs of a font whose lines of text are that many pixels high, in rising order."""
    # (it always has a space: that is what it shows for a letter that it has not)
    glyphs = [Glyph(c, height, weight, (1 << bits) - 1) for c in sorted(set(letters) | {" "})]
    digits = [glyph for glyph in glyphs if glyph.letter in "0123456789"]
    if digits:  # numbers do not move when they change
        if not any(glyph.letter.isalpha() for glyph in glyphs):
            digits.append(glyphs[0])
        width = max(glyph.advance for glyph in digits)
        for glyph in digits:
            glyph.left += (width - glyph.advance) // 2
            glyph.advance = width
    return glyphs


# --------------------------------------------------------------------------------------------------
# What it writes
def wrapped(words, indent="    "):
    """Words with commas between them, in lines of up to 100 letters."""
    found, line = [], indent
    for word in words:
        if len(line) + len(word) + 1 > 100:
            found.append(line.rstrip())
            line = indent
        line += word + ", "
    return found + [line.rstrip()]


def cpp(name, glyphs, height, bits, place=""):
    """The definition of a font. Its data is in the namespace `place`, if there is one."""
    codes = [ord(glyph.letter) for glyph in glyphs]
    in_a_row = next((i for i, code in enumerate(codes) if code != codes[0] + i), len(codes))
    lines, table, start = [], [], 0
    for glyph, code in zip(glyphs, codes):
        data = []
        for row in glyph.rows:
            whole = sum(part << (8 - bits - i * bits % 8) << 8 * (i * bits // 8)
                        for i, part in enumerate(row))
            data += whole.to_bytes((len(row) * bits + 7) // 8, "little")
        width = len(glyph.rows[0]) if glyph.rows else 0
        table.append(f"{{{start}, {glyph.advance}, {glyph.left}, {glyph.top}, "
                     f"{width}, {len(glyph.rows)}}}")
        if data:
            shown = {" ": "space", "\\": "backslash"}.get(glyph.letter, glyph.letter)
            lines.append(f"    // {shown if code < 127 else f'U+{code:04X}'}")
            lines += wrapped(f"0x{byte:02x}" for byte in data)
        start += len(data)
    more = codes[in_a_row:]
    inside = f"{place}::" if place else ""
    text = ["// clang-format off", "/// @cond"] + ([f"namespace {place} {{"] if place else [])
    text += [f"inline constexpr std::array<uint8_t, {start}> {name}Lines{{", *lines, "};"]
    text += [f"inline constexpr std::array<espp::render2d::Glyph, {len(glyphs)}> {name}Glyphs{{{{"]
    text += [*wrapped(table), "}};"]
    if more:
        text += [f"inline constexpr std::array<char16_t, {len(more)}> {name}More{{"]
        text += [*wrapped(f"0x{code:04x}" for code in more), "};"]
    text += ([f"}} // namespace {place}"] if place else []) + ["/// @endcond", "// clang-format on", ""]
    size = start + 12 * len(glyphs) + 2 * len(more)
    text += [f"/// @brief {len(glyphs)} letters with lines of text that are {height} pixels high, "
             f"{size / 1000:.1f} KB."]
    text += [f"inline constexpr espp::render2d::Font {name}{{"]
    text += [f"    .lines = {inside}{name}Lines,", f"    .height = {height},"]
    text += [f"    .first = '{chr(codes[0])}',", f"    .bits = {bits},"]
    text += [f"    .glyphs = {inside}{name}Glyphs,"]
    text += ([f"    .more = {inside}{name}More,"] if more else []) + ["};"]
    return "\n".join(text) + "\n"


def png(rows):
    """A picture with a byte for each pixel."""

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    size = struct.pack(">IIBBBBB", len(rows[0]), len(rows), 8, 0, 0, 0, 0)
    data = zlib.compress(b"".join(b"\0" + bytes(row) for row in rows), 9)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", size) + chunk(b"IDAT", data) + chunk(b"IEND", b"")


def written(glyphs, height, lines, bits, edge=4):
    """A picture of some lines of text, as the font shows them: white on dark."""
    most = (1 << bits) - 1
    by_letter = {glyph.letter: glyph for glyph in glyphs}
    width = max(sum(by_letter[c].advance for c in line) for line in lines) + 2 * edge
    picture = [[24] * width for _ in range(height * len(lines) + 2 * edge)]
    for number, line in enumerate(lines):
        x = edge
        for letter in line:
            glyph = by_letter[letter]
            for y, row in enumerate(glyph.rows, edge + number * height + glyph.top):
                for i, part in enumerate(row, x + glyph.left):
                    picture[y][i] += (255 - picture[y][i]) * part // most
            x += glyph.advance
    return picture


def weight_for(height):
    """How wide the strokes are, in halves of a pixel. (What is between two goes down.)"""
    return max(1.0, math.ceil(height / 6 - 0.5 - 1e-6) / 2)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", maxsplit=1)[0])
    parser.add_argument("--height", type=int, help="of a line of text, 12 to 200 pixels. Capitals "
                        "have about 0.7 of it")
    parser.add_argument("--name", default="kFont", help="what the font is called in C++")
    parser.add_argument("--letters", default=ASCII + MORE, help="which ones it has, besides the "
                        "space: all of ASCII and some signs if it is not said. (Write --letters=-+0 "
                        "if the first one is a -)")
    parser.add_argument("--add", default="", help="letters that it has as well, such as those "
                        "with accents")
    parser.add_argument("--weight", type=float, help="how wide the strokes are, pixels")
    parser.add_argument("--bits", type=int, choices=(1, 2, 4), default=2, help="for each pixel. "
                        "With 1 there are no smooth edges")
    parser.add_argument("-o", "--output", help="the header to write. It is printed if it is not said")
    parser.add_argument("--png", help="a picture of all letters to write as well")
    parser.add_argument("--builtin", action="store_true", help="write render2d_fonts.hpp")
    args = parser.parse_args()
    if args.builtin:
        write(builtin(), args.output)
        return
    if args.height is None or not 12 <= args.height <= 200:
        parser.error("--height has to be 12 to 200")
    weight = weight_for(args.height) if args.weight is None else args.weight
    least = 1 if args.bits == 1 else 0.75
    if not least <= weight <= args.height / 8:
        parser.error(f"--weight has to be {least} to {args.height / 8:g}")
    if not re.fullmatch("(?=.*[a-z])(?=.*[A-Z])[A-Za-z][A-Za-z0-9_]*", args.name):
        parser.error("--name has to be one for C++ with a small and a capital letter, such as kClock, "
                     "so that it is not one that C++ has already")
    letters = unicodedata.normalize("NFC", args.letters + args.add)
    glyphs = make(letters, args.height, weight, args.bits)
    if args.png:
        shown = [glyph.letter for glyph in glyphs]
        rows = ["".join(shown[i : i + 16]) for i in range(0, len(shown), 16)]
        with open(args.png, "wb") as file:
            file.write(png(written(glyphs, args.height, rows, args.bits)))
    write("// Made by make_font.py of espp's render2d component\n#pragma once\n\n#include <array>\n"
          "#include <cstdint>\n\n#include \"render2d_types.hpp\"\n\n"
          + cpp(args.name, glyphs, args.height, args.bits), args.output)


def write(text, path):
    """Write a header to a file, or print it. (It is all ASCII.)"""
    if path is None:
        sys.stdout.write(text)
        return
    with open(path, "w", encoding="utf-8", newline="\n") as file:
        file.write(text)


BUILTIN = (
    ("kFont16", 16, ASCII + MORE),
    ("kFont24", 24, ASCII + MORE),
    ("kFont32", 32, ASCII + MORE),
    ("kDigits48", 48, "0123456789+-.,:/%°"),
)


def builtin():
    """The header with the fonts that render2d has."""
    text = """// Made by python/make_font.py --builtin -o include/render2d_fonts.hpp: change that and not this
#pragma once

#include <array>
#include <cstdint>

#include "render2d_types.hpp"

namespace espp {
namespace render2d {
"""
    for name, height, letters in BUILTIN:
        text += cpp(name, make(letters, height, weight_for(height), 2), height, 2, "detail") + "\n"
    return text[:-1] + "} // namespace render2d\n} // namespace espp\n"


if __name__ == "__main__":
    main()
