#!/usr/bin/env python3
"""Make main/rocket.glb, the model of this example: a file as an editor for 3D models writes it.

It has a body with a texture (a PNG inside of the file), one mesh for the fins, which three nodes
have, a nozzle in one color, and a flame with a color for each vertex.
"""
import json
import math
import struct
import zlib

SIDES = 14


def chunk(name, data):
    return struct.pack(">I", len(data)) + name + data + struct.pack(">I", zlib.crc32(name + data))


def paint(width=64, height=64):
    """The texture of the body, from its nose down: a PNG."""
    rows = b""
    for y in range(height):
        rows += b"\0"
        for x in range(width):
            v, around = y / height, abs(((x + 0.5) / width * 2) % 1 - 0.5) * 2  # two windows
            from_window = math.hypot((1 - around) * 1.55, (v - 0.42) * 2.3)
            if v < 0.24:
                color = (205, 45, 40)
            elif v < 0.27:
                color = (245, 200, 70)
            elif from_window < 0.22:
                color = (70, 150, 205) if (1 - around) + v > 0.42 else (170, 220, 245)
            elif from_window < 0.3:
                color = (95, 100, 115)
            elif 0.68 < v < 0.8:
                color = (40, 45, 60) if (x // 4 + int(v * 100) // 6) % 2 else (235, 235, 240)
            else:
                shade = 226 if y % 16 == 15 else 240
                color = (shade, shade, min(shade + 6, 255))
            rows += bytes(color)
    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) + chunk(b"IDAT", zlib.compress(rows, 9)) + chunk(b"IEND", b"")


class File:
    def __init__(self):
        self.data = b""
        self.views, self.accessors = [], []

    def view(self, data):
        self.data += b"\0" * (-len(self.data) % 4)
        self.views.append({"buffer": 0, "byteOffset": len(self.data), "byteLength": len(data)})
        self.data += data
        return len(self.views) - 1

    def numbers(self, rows, kind, code=("f", 5126), **more):
        flat = [n for row in rows for n in row]
        view = self.view(struct.pack(f"<{len(flat)}{code[0]}", *flat))
        accessor = {"bufferView": view, "componentType": code[1], "count": len(rows), "type": kind, **more}
        if kind == "VEC3" and code[0] == "f":
            accessor["min"] = [min(row[i] for row in rows) for i in range(3)]
            accessor["max"] = [max(row[i] for row in rows) for i in range(3)]
        self.accessors.append(accessor)
        return len(self.accessors) - 1

    def triangles(self, corners):
        return self.numbers([(i,) for i in corners], "SCALAR", ("H", 5123))


def turned(profile):
    """A shape that is round about y: from how far out it is at each height, from the top down."""
    points, normals, places, triangles = [], [], [], []
    length = [0.0]
    for (y0, r0), (y1, r1) in zip(profile, profile[1:]):
        length.append(length[-1] + math.hypot(y1 - y0, r1 - r0))
    for row, (y, r) in enumerate(profile):
        before, after = profile[max(row - 1, 0)], profile[min(row + 1, len(profile) - 1)]
        up, out = after[1] - before[1], before[0] - after[0]
        size = math.hypot(up, out)
        for side in range(SIDES + 1):
            angle = 2 * math.pi * side / SIDES
            points.append((r * math.sin(angle), y, r * math.cos(angle)))
            normals.append((out / size * math.sin(angle), up / size, out / size * math.cos(angle)))
            places.append((side / SIDES, length[row] / length[-1]))
    for row in range(len(profile) - 1):
        for side in range(SIDES):
            a = row * (SIDES + 1) + side
            b = a + SIDES + 1
            if profile[row][1] > 0:
                triangles += [a, b, a + 1]
            if profile[row + 1][1] > 0:
                triangles += [a + 1, b, b + 1]
    return points, normals, places, triangles


file = File()
body = turned([(2.5, 0.0), (2.42, 0.07), (2.2, 0.2), (1.9, 0.33), (1.5, 0.43), (1.0, 0.46), (0.5, 0.42), (0.15, 0.32)])
nozzle = turned([(0.17, 0.2), (0.05, 0.21), (-0.1, 0.27)])
flame = turned([(-0.05, 0.15), (-0.25, 0.19), (-0.5, 0.12), (-0.85, 0.0)])
glow = [(255, 240, 170, 255), (255, 170, 30, 255), (240, 60, 10, 255), (120, 10, 0, 255)]

# a fin, without normals: so its sides are flat
fin = [(x, y, z) for z in (0.035, -0.035) for x, y in ((0.36, 0.85), (0.36, 0.2), (0.85, -0.12), (0.85, 0.28))]
fin_triangles = [0, 1, 2, 0, 2, 3, 4, 6, 5, 4, 7, 6]
for i in range(4):
    j = (i + 1) % 4
    fin_triangles += [i, i + 4, j + 4, i, j + 4, j]

attributes = {
    "body": {"POSITION": file.numbers(body[0], "VEC3"), "NORMAL": file.numbers(body[1], "VEC3"),
             "TEXCOORD_0": file.numbers(body[2], "VEC2")},
    "nozzle": {"POSITION": file.numbers(nozzle[0], "VEC3"), "NORMAL": file.numbers(nozzle[1], "VEC3")},
    "flame": {"POSITION": file.numbers(flame[0], "VEC3"),
              "COLOR_0": file.numbers([c for c in glow for _ in range(SIDES + 1)], "VEC4", ("B", 5121), normalized=True)},
    "fin": {"POSITION": file.numbers(fin, "VEC3")},
}
corners = {"body": body[3], "nozzle": nozzle[3], "flame": flame[3], "fin": fin_triangles}
names = ["body", "nozzle", "flame", "fin"]
meshes = [{"name": name, "primitives": [{"attributes": attributes[name], "indices": file.triangles(corners[name]),
                                         "material": i}]} for i, name in enumerate(names)]
picture = file.view(paint())
nodes = [{"name": "rocket", "children": list(range(1, 7))}]
nodes += [{"name": name, "mesh": i} for i, name in enumerate(names[:3])]
for i in range(3):
    half = math.pi * i / 3 + math.pi / 12
    nodes.append({"name": f"fin {i + 1}", "mesh": 3, "rotation": [0, math.sin(half), 0, math.cos(half)]})


def plain(name, color, **more):
    return {"name": name, "pbrMetallicRoughness": {"baseColorFactor": [*color, 1]}, **more}


text = json.dumps({
    "asset": {"version": "2.0", "generator": "make_rocket.py of espp"},
    "scene": 0, "scenes": [{"nodes": [0]}], "nodes": nodes, "meshes": meshes,
    "materials": [
        {"name": "paint", "pbrMetallicRoughness": {"baseColorTexture": {"index": 0}}},
        plain("metal", (0.12, 0.13, 0.16), doubleSided=True),
        plain("fire", (1, 1, 1), extensions={"KHR_materials_unlit": {}}),
        plain("red", (0.6, 0.03, 0.02)),
    ],
    "extensionsUsed": ["KHR_materials_unlit"],
    "textures": [{"source": 0}], "images": [{"bufferView": picture, "mimeType": "image/png"}],
    "accessors": file.accessors, "bufferViews": file.views, "buffers": [{"byteLength": len(file.data)}],
}, separators=(",", ":")).encode()
text += b" " * (-len(text) % 4)
file.data += b"\0" * (-len(file.data) % 4)
size = 12 + 8 + len(text) + 8 + len(file.data)
with open("main/rocket.glb", "wb") as out:
    out.write(struct.pack("<4sII", b"glTF", 2, size))
    out.write(struct.pack("<I4s", len(text), b"JSON") + text)
    out.write(struct.pack("<I4s", len(file.data), b"BIN\0") + file.data)
print(size, "bytes")
