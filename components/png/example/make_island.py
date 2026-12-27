#!/usr/bin/env python3
"""Make main/island.png, the picture of this example: 128 x 48 pixels with a palette of 16 colors."""
import math
import struct
import zlib

WIDTH, HEIGHT = 128, 48
COLORS = [(20, 30, 80), (45, 60, 125), (90, 90, 150), (170, 120, 140), (240, 160, 110), (255, 235, 150),
          (15, 45, 90), (35, 80, 130), (90, 150, 180), (190, 165, 105), (225, 205, 145), (100, 65, 35),
          (140, 95, 55), (25, 95, 45), (50, 140, 60), (255, 255, 235)]


def color(x, y):
    if y >= 32:  # the sea, with the sun in it
        wave = math.sin(x * 0.55 + y * 1.7) + math.sin(x * 0.21 - y * 2.3)
        if abs(x - 30) < 3 + (y - 32) * 0.7 and wave > -0.4:
            return 5 if wave > 0.6 else 4
        return 8 if wave > 1.5 else 7 if wave > 0.1 else 6
    beach = 32 - 5.5 * max(0, 1 - ((x - 88) / 24) ** 2) ** 0.5
    if y >= beach and abs(x - 88) < 24:
        return 9 if (x * 7 + y * 5) % 11 < 3 else 10
    trunk = 90 + 5 * math.sin((27 - y) / 12)
    if 9 <= y < 28 and abs(x - trunk) < 1.6:
        return 11 if y % 3 == 0 else 12
    for way, drop in ((-1, 0.055), (1, 0.055), (-0.6, 0.02), (0.6, 0.02), (-1.1, 0.11), (1.1, 0.11)):
        out = (x - 95) / way
        if 0 <= out < 17 and abs(y - (9 - 0.28 * out + drop * out * out)) < 1.3 - out * 0.05:
            return 13 if (x + y) % 3 == 0 else 14
    from_sun = math.hypot(x - 30, y - 27)
    if from_sun < 8:
        return 15 if from_sun < 6 else 5
    return max(0, min(4, int(y / 32 * 5.2 + (4 - from_sun / 8 if from_sun < 24 else 0) * 0.35)))


rows = b"".join(b"\0" + bytes(color(x, y) << 4 | color(x + 1, y) for x in range(0, WIDTH, 2)) for y in range(HEIGHT))


def chunk(name, data):
    return struct.pack(">I", len(data)) + name + data + struct.pack(">I", zlib.crc32(name + data))


with open("main/island.png", "wb") as file:
    file.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", WIDTH, HEIGHT, 4, 3, 0, 0, 0)))
    file.write(chunk(b"PLTE", bytes(c for rgb in COLORS for c in rgb)))
    file.write(chunk(b"IDAT", zlib.compress(rows, 9)) + chunk(b"IEND", b""))
