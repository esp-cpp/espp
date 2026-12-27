#!/usr/bin/env python3
"""Write the pictures that png_host_test.cpp reads, with python's own zlib.

One for each kind of pixels, and each with every filter: what is at a place follows from where it
is (`sample()`), and the test works out the same. Run it in this directory.
"""
import struct
import zlib

WIDTH, HEIGHT = 37, 23


def sample(x, y, channel, bits):
    """The value of a channel: smooth in some parts, and like noise in others."""
    value = 37 * x + 91 * y * (channel + 1) if (x // 8 + y // 8) % 2 else x * x * 257 + y * 13 * (channel + 3)
    return value * 2654435761 % 2**32 >> 32 - bits if y % 5 == 4 else value % 2**bits


def filtered(kind, row, above, size):
    out = bytearray([kind])
    for i, byte in enumerate(row):
        left = row[i - size] if i >= size else 0
        corner = above[i - size] if i >= size else 0
        up = above[i]
        by = left + up - corner
        nearest = min((abs(by - left), 0, left), (abs(by - up), 1, up), (abs(by - corner), 2, corner))[2]
        out.append((byte - (0, left, up, (left + up) // 2, nearest)[kind]) % 256)
    return bytes(out)


def chunk(name, data):
    return struct.pack(">I", len(data)) + name + data + struct.pack(">I", zlib.crc32(name + data))


def picture(kind, bits, clear=b"", level=9, pieces=1, strategy=zlib.Z_DEFAULT_STRATEGY):
    channels = {0: 1, 2: 3, 3: 1, 4: 2, 6: 4}[kind]
    size = max(channels * bits // 8, 1)
    above = bytes((WIDTH * channels * bits + 7) // 8)
    raw = b""
    for y in range(HEIGHT):
        together = 0
        for x in range(WIDTH):
            for channel in range(channels):
                together = together << bits | sample(x, y, channel, bits)
        together <<= -WIDTH * channels * bits % 8
        row = together.to_bytes(len(above), "big")
        raw += filtered(y % 5, row, above, size)
        above = row
    packer = zlib.compressobj(level, zlib.DEFLATED, 15, 9, strategy)
    packed = packer.compress(raw) + packer.flush()
    data = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", WIDTH, HEIGHT, bits, kind, 0, 0, 0))
    data += chunk(b"tEXt", b"Comment\0not a part of the picture")
    if kind == 3:
        colors = b"".join(bytes([i * 7 % 256, 255 - i, i * i % 256]) for i in range(2**bits))
        data += chunk(b"PLTE", colors)
    if clear:
        data += chunk(b"tRNS", clear)
    step = len(packed) // pieces + 1
    for i in range(0, len(packed), step):
        data += chunk(b"IDAT", packed[i : i + step])
    return data + chunk(b"IEND", b"")


def save(name, data):
    with open(name + ".png", "wb") as file:
        file.write(data)


for of_kind, all_bits in {0: (1, 2, 4, 8, 16), 2: (8, 16), 3: (1, 2, 4, 8), 4: (8, 16), 6: (8, 16)}.items():
    for of_bits in all_bits:
        save(f"{of_kind}_{of_bits}", picture(of_kind, of_bits))
# with colors that are transparent
save("0_4_clear", picture(0, 4, struct.pack(">H", 5)))
save("0_16_clear", picture(0, 16, struct.pack(">H", sample(3, 2, 0, 16))))
save("2_8_clear", picture(2, 8, struct.pack(">HHH", *(sample(9, 3, c, 8) for c in range(3)))))
save("2_16_clear", picture(2, 16, struct.pack(">HHH", *(sample(9, 3, c, 16) for c in range(3)))))
save("3_4_clear", picture(3, 4, bytes(range(0, 170, 17))))
# packed in other ways: not at all, with the fixed codes, and in many pieces
save("6_8_stored", picture(6, 8, level=0))
save("6_8_fixed", picture(6, 8, strategy=zlib.Z_FIXED))
save("6_8_pieces", picture(6, 8, pieces=200))
