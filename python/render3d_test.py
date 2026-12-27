"""Test of the bindings that draw in 3D: espp.render3d, espp.gltf and espp.png.

Checks through python: what is to be seen of simple things and in which colors, the same
picture from strips and as a whole, textures with holes, meshes made by hand and from the
shapes of espp.collision, models from files and from bytes and what they keep alive, pictures
of other kinds from a python function, and what cannot be read.

Exit code 0 on full pass, 1 on any failure.
"""

import gc
import math
import pathlib
import struct
import sys
import tempfile
import zlib

import espp

collision, gltf, png, render3d = espp.collision, espp.gltf, espp.png, espp.render3d
COMPONENTS = pathlib.Path(__file__).resolve().parent.parent / "components"

failures = 0


def check(cond, what):
    global failures
    if not cond:
        failures += 1
        print(f"FAIL: {what}")


def raises(exception, call):
    """Whether call() raises the exception."""
    try:
        call()
    except exception:
        return True
    return False


def png_of(width, height, pixels):
    """A PNG with four bytes for each pixel."""

    def chunk(name, data):
        return struct.pack(">I", len(data)) + name + data + struct.pack(">I", zlib.crc32(name + data))

    rows = b"".join(b"\0" + pixels[4 * width * y : 4 * width * (y + 1)] for y in range(height))
    header = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) + chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b"")


RED, GREEN, BLUE = (render3d.rgb565(*c) for c in ((255, 0, 0), (0, 255, 0), (0, 0, 255)))
check((RED, GREEN, BLUE) == (0xF800, 0x07E0, 0x001F), "rgb565")


class View:
    """A small picture, seen from (0, 0, 5) toward the origin."""

    def __init__(self, **config):
        self.renderer = render3d.Renderer(64, 48, strip_height=10, **config)
        self.camera = render3d.Camera((0, 0, 5), (0, 0, 0))

    def begin(self, **light):
        self.renderer.begin(self.camera, **light)
        return self.renderer

    def at(self, x, y):
        """The color of a pixel."""
        i = 3 * (64 * y + x)
        return tuple(self.renderer.picture()[i : i + 3])


view = View(background=BLUE)
r = view.begin()
check((r.width, r.height, r.strips) == (64, 48, 5), "the renderer's size")
check([(r.first_line(i), r.lines(i)) for i in (0, 4, 5)] == [(0, 10), (40, 8), (0, 0)], "strips")
check(view.at(32, 24) == (0, 0, 255), "nothing is drawn: the background")

# --- a box, where it is and in which color -----------------------------------------------

box = render3d.make_box((1, 1, 1))
check((len(box.vertices), len(box.triangles)) == (24, 36), "a box")
check(box.center == (0, 0, 0) and math.isclose(box.radius, math.sqrt(3), rel_tol=1e-6), "a box's sphere")
r = view.begin()
check(r.draw(box, color=RED, lit=False), "the box is in view")
check(view.at(32, 24) == (255, 0, 0) and view.at(2, 2) == (0, 0, 255), "the box is in the middle")
check(r.counts.meshes_drawn == 1 and r.counts.triangles == 12 and r.counts.triangles_drawn == 2, "counts")
r = view.begin()
check(r.draw(box, collision.Frame3f((2.2, 0, 0)), color=RED, lit=False), "beside the middle")
check(view.at(32, 24) == (0, 0, 255) and view.at(60, 24) == (255, 0, 0), "x is to the right")
r = view.begin()
r.draw(box, collision.Frame3f((0, 1.8, 0)), color=RED, lit=False)
check(view.at(32, 3) == (255, 0, 0) and view.at(32, 40) == (0, 0, 255), "y is up")
check(not view.begin().draw(box, collision.Frame3f((0, 0, 50))), "behind the camera")

# light: the side that faces it is bright, and in the dark there is only what is all round
brightness = []
for light, ambient in (((0, 0, 1), 0), ((0, 0, -1), 0), ((0, 0, -1), 0.5)):
    r = view.begin(light=light, ambient=ambient)
    r.draw(box)
    brightness.append(view.at(32, 24)[0])
check(brightness[0] == 255 and brightness[1] == 0 and 120 <= brightness[2] <= 135, f"light: {brightness}")

# --- strips, and the byte order of a display ---------------------------------------------

r = view.begin()
r.draw(render3d.make_ball(1.2), color=GREEN)
strips = b"".join(r.render(i) for i in range(r.strips))
check(len(strips) == 2 * 64 * 48, "all strips together")
pixels = struct.unpack(f"<{64 * 48}H", strips)
whole = b"".join(bytes(((p >> 11) * 255 // 31, (p >> 5 & 63) * 255 // 63, (p & 31) * 255 // 31)) for p in pixels)
check(whole == r.picture(), "the picture is made of its strips")
swapped = View(background=BLUE, swap_bytes=True)
s = swapped.begin()
s.draw(render3d.make_ball(1.2), color=GREEN)
check(struct.unpack(f">{64 * 48}H", b"".join(s.render(i) for i in range(s.strips))) == pixels, "bytes swapped")
check(s.picture() == whole, "and the picture is the same")
check(raises(IndexError, lambda: r.render(5)), "a strip that there is not")

# --- textures ----------------------------------------------------------------------------

four = bytes([255, 0, 0, 255, 0, 255, 0, 255, 0, 0, 0, 0, 255, 255, 255, 255])  # red, green, hole, white
square = render3d.Mesh(
    [(-1, 1, 0), (-1, -1, 0), (1, -1, 0), (1, 1, 0)],
    [0, 1, 2, 0, 2, 3],
    normals=[(0, 0, 1)] * 4,
    places=[(0, 0), (0, 1), (1, 1), (1, 0)],
)
for holes in (False, True):
    r = view.begin()
    # (nothing else keeps the texture)
    r.draw(square, texture=render3d.Texture(2, 2, four, holes=holes), lit=False)
    gc.collect()
    found = [view.at(x, y) for x, y in ((28, 20), (36, 20), (28, 28), (36, 28))]
    third = (0, 0, 255) if holes else (0, 0, 0)
    check(found == [(255, 0, 0), (0, 255, 0), third, (255, 255, 255)], f"a texture, holes {holes}: {found}")
r = view.begin()
r.draw(square, collision.Frame3f(rotation=(0, 0, 1, 0)), color=RED)
check(view.at(32, 24) == (0, 0, 255), "from behind it is not to be seen")
r = view.begin()
r.draw(square, collision.Frame3f(rotation=(0, 0, 1, 0)), color=RED, lit=False, two_sided=True)
check(view.at(32, 24) == (255, 0, 0), "but with both sides it is")
colored = render3d.Mesh(square.vertices, square.triangles, colors=[RED, RED, GREEN, GREEN])
r = view.begin()
r.draw(colored, lit=False)
left, right = view.at(24, 24), view.at(40, 24)
check(left[0] > 180 > 70 > left[1] and right[1] > 180 > 70 > right[0], f"colors of vertices: {left}, {right}")

# --- the shapes of collision -------------------------------------------------------------

for shape in (
    collision.Box3f((0.5, 0.4, 0.3), radius=0.1),
    collision.Ball3f(radius=0.7),
    collision.Capsule3f((-0.5, 0, 0), (0.5, 0, 0), radius=0.3),
):
    mesh = render3d.make_shape(shape)
    # each vertex is on the surface of what it looks like
    off = max(
        abs(collision.signed_distance(shape, collision.Frame3f(), collision.Ball3f(p), collision.Frame3f()).distance)
        for p in mesh.vertices
    )
    check(off < (0.08 if isinstance(shape, collision.Box3f) else 1e-3), f"{shape}: {off} off")
check(len(render3d.make_floor(3, 3, pieces=2).triangles) == 24, "a floor")
check(len(render3d.make_capsule((0, 0, 0), (0, 1, 0), 0.2).vertices) > 20, "a capsule")

# --- pictures ----------------------------------------------------------------------------

data = png_of(2, 2, four)
info = png.info(data)
check((info.width, info.height, info.transparent) == (2, 2, True), "png.info")
check(png.decode(data) == (2, 2, four), "png.decode")
check(png.info(b"something else") is None, "no PNG")
check(raises(ValueError, lambda: png.decode(b"something else")), "no PNG to decode")
check(raises(ValueError, lambda: png.decode(data[:-20])), "a PNG that is cut off")
island = (COMPONENTS / "png/example/main/island.png").read_bytes()
width, height, decoded = png.decode(island)
check((width, height, len(decoded)) == (128, 48, 4 * 128 * 48), "the picture of the example")

# --- models ------------------------------------------------------------------------------

path = COMPONENTS / "gltf/example/main/rocket.glb"
rocket = gltf.load(path.read_bytes(), largest_texture=64, to_middle=True)
check([p.name for p in rocket.parts] == ["body", "nozzle", "flame", "fin 1", "fin 2", "fin 3"], "parts")
body, nozzle, flame = rocket.parts[:3]
check(body.textured and body.lit and not body.two_sided and body.triangles == 182, "the body")
check(not nozzle.textured and nozzle.two_sided and not flame.lit, "the nozzle and the flame")
counts = rocket.counts
check((counts.triangles, counts.textures, counts.left_out, counts.pictures_left_out) == (344, 1, 0, 0), "counts")
check(max(map(abs, rocket.center)) < 1e-5 and 1.6 < rocket.half[1] < 1.7, "where it is")
by_path = gltf.load_file(path, largest_texture=64, to_middle=True)
pictures = []
for model in (rocket, by_path):
    r = view.begin()
    check(r.draw(model, collision.Frame3f((0, 0, 0))), "the rocket is in view")
    pictures.append(r.picture())
check(pictures[0] == pictures[1] and len(set(pictures[0])) > 20, "the same from bytes and from a file")
large = gltf.load(path.read_bytes(), scale=10)
check(abs(large.half[1] / rocket.half[1] - 10) < 1e-3, "ten times as large")
# a part keeps its model, and a picture what is in it
part = gltf.load(path.read_bytes()).parts[0]
r = view.begin()
r.draw(gltf.load(path.read_bytes(), to_middle=True, largest_texture=64))
gc.collect()
check(part.name == "body" and part.vertices > 0, "a part without its model")
check(r.picture() == pictures[0], "a picture of a model that nothing else keeps")


def glb(picture, kind):
    """A square with a picture on it."""
    numbers = struct.pack("<12f", -1, 1, 0, -1, -1, 0, 1, -1, 0, 1, 1, 0) + struct.pack("<8f", 0, 0, 0, 1, 1, 1, 1, 0)
    numbers += struct.pack("<6H", 0, 1, 2, 0, 2, 3)
    text = (
        '{"asset":{"version":"2.0"},"nodes":[{"mesh":0,"name":"W\\u00fcrfel"}],"meshes":[{"primitives":[{"attributes":'
        '{"POSITION":0,"TEXCOORD_0":1},"indices":2,"material":0}]}],"materials":[{"pbrMetallicRoughness":'
        '{"baseColorTexture":{"index":0}},"extensions":{"KHR_materials_unlit":{}}}],"textures":[{"source":0}],'
        '"images":[{"bufferView":3,"mimeType":"%s"}],"accessors":['
        '{"bufferView":0,"componentType":5126,"count":4,"type":"VEC3"},'
        '{"bufferView":1,"componentType":5126,"count":4,"type":"VEC2"},'
        '{"bufferView":2,"componentType":5123,"count":6,"type":"SCALAR"}],"bufferViews":['
        '{"buffer":0,"byteLength":48},{"buffer":0,"byteOffset":48,"byteLength":32},'
        '{"buffer":0,"byteOffset":80,"byteLength":12},{"buffer":0,"byteOffset":92,"byteLength":%d}],'
        '"buffers":[{"byteLength":%d}]}' % (kind, len(picture), 92 + len(picture))
    ).encode()
    text += b" " * (-len(text) % 4)
    binary = numbers + picture + b"\0" * (-len(picture) % 4)
    size = 28 + len(text) + len(binary)
    return (
        struct.pack("<4sII", b"glTF", 2, size)
        + struct.pack("<I4s", len(text), b"JSON") + text
        + struct.pack("<I4s", len(binary), b"BIN\0") + binary
    )


def corners(model):
    """The four pixels of its picture, as they are seen."""
    renderer = view.begin()
    renderer.draw(model)
    return [view.at(x, y) for x, y in ((28, 20), (36, 20), (28, 28), (36, 28))]


seen = [(255, 0, 0), (0, 255, 0), (0, 0, 0), (255, 255, 255)]
model = gltf.load(glb(data, "image/png"))
check(corners(model) == seen, "a PNG in a model")
check(model.parts[0].name == "Würfel", "a name with an umlaut")
asked = []


def decode_other(picture):
    asked.append(picture)
    return (2, 2, four) if picture == b"a JPEG" else None


model = gltf.load(glb(b"a JPEG", "image/jpeg"), decode_picture=decode_other)
check(asked == [b"a JPEG"] and corners(model) == seen, "a picture that python decodes")
model = gltf.load(glb(b"not one", "image/jpeg"), decode_picture=decode_other)
check(model.counts.pictures_left_out == 1 and not model.parts[0].textured, "one that it does not know")
check(gltf.load(glb(b"a JPEG", "image/jpeg")).counts.pictures_left_out == 1, "without such a function")
check(raises(ValueError, lambda: gltf.load(glb(b"a JPEG", "x"), decode_picture=lambda p: (3, 3, four))),
      "a picture that is not as large as it is said to be")
check(raises(ZeroDivisionError, lambda: gltf.load(glb(b"a JPEG", "x"), decode_picture=lambda p: 1 // 0)),
      "an error in such a function")

# --- what cannot be read, or makes no sense ----------------------------------------------

check(raises(ValueError, lambda: gltf.load(b"")), "no data")
check(raises(ValueError, lambda: gltf.load(b"something else, which is long enough")), "no glTF")
check(raises(ValueError, lambda: gltf.load(path.read_bytes()[:5000])), "a file that is cut off")
check(raises(MemoryError, lambda: gltf.load(path.read_bytes(), most_bytes=1000)), "more than it may take")
with tempfile.TemporaryDirectory() as folder:
    check(raises(FileNotFoundError, lambda: gltf.load_file(folder + "/nothing.glb")), "no file")
check(raises(ValueError, lambda: gltf.load(path.read_bytes(), scale=math.nan)), "a scale that is no number")
check(raises(ValueError, lambda: render3d.Renderer(0, 10)), "a renderer without a size")
check(raises(ValueError, lambda: render3d.Renderer(max_vertices=70000)), "one for too many vertices")
check(raises(ValueError, lambda: render3d.Camera((1, 2, 3), (1, 2, 3))), "a camera that looks nowhere")
check(raises(ValueError, lambda: render3d.Camera((0, 0, 1), (0, 0, 0), nearest=0)), "a camera with no nearest")
check(raises(ValueError, lambda: render3d.Texture(3, 2, bytes(24))), "a texture of three pixels")
check(raises(ValueError, lambda: render3d.Texture(2, 2, bytes(15))), "a texture with too few bytes")
check(raises(ValueError, lambda: render3d.Mesh([(0, 0, 0)] * 3, [0, 1, 3])), "a corner that is no vertex")
check(raises(ValueError, lambda: render3d.Mesh([(0, 0, 0)] * 3, [0, 1])), "two corners")
check(raises(ValueError, lambda: render3d.Mesh([(0, 0, 0)] * 3, [0, 1, 2], colors=[1])), "too few colors")
check(raises(TypeError, lambda: render3d.make_shape(None)), "no shape")
check(raises(TypeError, lambda: view.begin().draw(None)), "nothing to draw")
for thing in (box, view.renderer, rocket, body, info, render3d.Texture(2, 2, four)):
    check(repr(thing).startswith("<"), f"repr: {thing!r}")

if failures:
    print(f"render3d: {failures} checks failed")
    sys.exit(1)
print("render3d: all checks passed")
