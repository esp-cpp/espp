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
import threading
import time
import zlib
from concurrent.futures import ThreadPoolExecutor

import espp

collision, gltf, png, render2d, render3d = espp.collision, espp.gltf, espp.png, espp.render2d, espp.render3d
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


def png_of(width, height, pixels, kind=6, palette=b"", opacity=b""):
    """A PNG with four bytes for each pixel, or of kind 3 with a byte that is the number of a color."""

    def chunk(name, data):
        return struct.pack(">I", len(data)) + name + data + struct.pack(">I", zlib.crc32(name + data))

    size = len(pixels) // height
    rows = b"".join(b"\0" + pixels[size * y : size * (y + 1)] for y in range(height))
    chunks = chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, kind, 0, 0, 0))
    chunks += (chunk(b"PLTE", palette) + chunk(b"tRNS", opacity)) if palette else b""
    return b"\x89PNG\r\n\x1a\n" + chunks + chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b"")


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

# --- light -------------------------------------------------------------------------------

floor = render3d.make_floor(4, 4, pieces=32)
above = render3d.Camera((0, 10, 0), (0, 0, 0), up=(0, 0, -1), field_of_view=0.6)


def lit(x, z, texture=None, **light):
    """The color of the floor at a place, seen from above."""
    renderer = render3d.Renderer(100, 100, max_vertices=4000, max_triangles=4000)
    renderer.begin(above, **{"light": (0, 1, 0), "ambient": 0, "light_color": 0, **light})
    renderer.draw(floor, texture=texture)
    scale = 50 / (10 * math.tan(0.3))
    i = 3 * (100 * int(50 + z * scale) + int(50 + x * scale))
    return tuple(renderer.picture()[i : i + 3])


white = render3d.Texture(1, 1, bytes((255, 255, 255, 255)))
lamps = [render3d.Lamp((-2, 1, 0), color=RED, reach=2), render3d.Lamp((2, 1, 0), color=BLUE, reach=2, brightness=1.5)]
for texture, least in ((None, 0), (white, 9)):  # (a texture is never all dark)
    seen = lit(-2, 0, texture, lamps=lamps)
    check(100 < seen[0] < 180 and max(seen[1:]) <= least, f"a red lamp: {seen}")
    seen = lit(2, 0, texture, lamps=lamps)
    check(180 < seen[2] < 255 and max(seen[:2]) <= least, f"a blue one that is brighter: {seen}")
    check(max(lit(0, 3, texture, lamps=lamps)) <= least, "where none of them reaches")
    check(max(lit(-2, 0, texture)) <= least, "without lamps")
    seen = lit(1, 1, texture, light_color=render3d.rgb565(255, 128, 0))
    check(seen[0] > 240 and 115 < seen[1] < 140 and seen[2] <= least, f"light with a color: {seen}")
    seen = lit(1, 1, texture, ambient=0.5, ambient_color=GREEN, light_color=RED)
    check(110 < seen[0] < 140 and 110 < seen[1] < 140 and seen[2] <= least, f"and from all round: {seen}")
check(lit(1, 1, light_color=0xFFFF) == (255, 255, 255), "white light")
check(lit(-2, 0, lamps=tuple(lamps)) == lit(-2, 0, lamps=lamps), "lamps in a tuple")
one = lamps[0]
check((one.position, one.reach, one.color, one.brightness) == ((-2, 1, 0), 2, RED, 1), f"a lamp: {one}")
# the renderer has its own ones until the next picture begins
r = render3d.Renderer(100, 100, max_vertices=4000, max_triangles=4000)
passing = [render3d.Lamp((0, 1, 0), color=GREEN)]
r.begin(above, ambient=0, light_color=0, lamps=passing)
passing[0] = None
del passing
gc.collect()
trash = [[render3d.Lamp((0, 1, 0), color=RED)] for _ in range(100)]
r.draw(floor)
seen = tuple(r.picture()[3 * 5050 : 3 * 5050 + 3])
check(seen[1] > 100 and seen[0] == 0, f"lamps that are gone already: {seen}")
del trash
for wrong in ({"reach": 0}, {"reach": -1}, {"reach": math.nan}, {"brightness": -1}, {"brightness": math.nan}):
    check(raises(ValueError, lambda: render3d.Lamp((0, 0, 0), **wrong)), f"no lamp: {wrong}")
check(raises(TypeError, lambda: r.begin(above, lamps=[None])), "nothing as a lamp")
check(raises(TypeError, lambda: r.begin(above, lamps=one)), "a lamp that is not in a list")

# --- sprites, shadows and fog ------------------------------------------------------------

def from_above(place=(0, 0), **more):
    """The color of the floor at a place, seen from above, after draw(renderer)."""
    r = render3d.Renderer(100, 100, max_vertices=4000, max_triangles=4000)
    draw = more.pop("draw", lambda r: None)
    r.begin(above, light=(0, 1, 0), ambient=1, **more)
    r.draw(floor, lit=False)
    draw(r)
    picture = r.picture()
    scale = 50 / (10 * math.tan(0.3))
    i = 3 * (100 * int(50 + place[1] * scale) + int(50 + place[0] * scale))
    return tuple(picture[i : i + 3])

WHITE = (255, 255, 255)
check(from_above() == WHITE, f"the floor by itself: {from_above()}")
sprite = render3d.Sprite((0, 1, 0), width=2, height=2, color=RED)
seen = from_above(draw=lambda r: check(r.draw_sprites([sprite]) is True, "a sprite is seen"))
check(seen == (255, 0, 0), f"a sprite: {seen}")
seen = from_above(draw=lambda r: r.draw_sprites((sprite,), blend=render3d.Blend.Mix, opacity=0.5))
check(seen[0] == 255 and 120 < seen[1] < 136, f"half of it: {seen}")
seen = from_above(draw=lambda r: r.draw_sprites([sprite], texture=render3d.Texture(1, 1, bytes([255, 255, 0, 255]))))
check(seen == (255, 0, 0), f"with a texture, which has its color: {seen}")
check(from_above(draw=lambda r: check(r.draw_sprites([]) is False, "no sprites")) == WHITE, "nothing drawn")
parts = render3d.Texture(2, 1, bytes([255, 0, 0, 255, 0, 0, 255, 255]))
for part, color in (((0, 0, 0.5, 1), (255, 0, 0)), ((0.5, 0, 0.5, 1), (0, 0, 255)), ((1, 0, -0.5, 1), (0, 0, 255))):
    one = render3d.Sprite((0, 1, 0), width=2, height=2, part=part)
    check(one.part == part, f"its part: {one.part}")
    seen = from_above(draw=lambda r: r.draw_sprites([one], texture=parts))
    check(seen == color, f"part {part} of a texture: {seen}")
one = render3d.Sprite((1, 2, 3), width=4, height=5, turn=0.5, along=(0, 1, 0), color=GREEN, opacity=0.25)
check((one.position, one.width, one.height, one.turn, one.along, one.color, one.opacity)
      == ((1, 2, 3), 4, 5, 0.5, (0, 1, 0), GREEN, 0.25), f"a sprite: {one}")
check(raises(ValueError, lambda: render3d.Sprite((0, 0, 0), width=0)), "a sprite without a size")
check(raises(TypeError, lambda: view.begin().draw_sprites([None])), "nothing as a sprite")

ball = render3d.make_ball(1)
high = collision.Frame3f((0, 3, 0))
seen = from_above(place=(0.8, 0.8), draw=lambda r: r.draw_shadow(ball, high))
check(seen == WHITE, f"beside the shadow: {seen}")
seen = from_above(draw=lambda r: check(r.draw_shadow(ball, high) is True, "a shadow is seen"))
check(120 < seen[0] < 136, f"in it: {seen}")
seen = from_above(draw=lambda r: r.draw_shadow(ball, high, opacity=1, color=BLUE))
check(seen == (0, 0, 255), f"with a color: {seen}")
check(from_above(draw=lambda r: r.draw_shadow(ball, high, normal=(0, -1, 0))) == WHITE, "on a ceiling")
check(from_above(draw=lambda r: r.draw_shadow(ball, high, on=(0, 5, 0))) == WHITE, "above the ball")

fog = render3d.Fog(2, 8, color=BLUE)
check((fog.start, fog.end, fog.color, fog.background) == (2, 8, BLUE, True), f"fog: {fog}")
seen = from_above(fog=fog)
check(seen == (0, 0, 255), f"beyond the fog: {seen}")
seen = from_above(fog=render3d.Fog(100, 200))
check(seen == WHITE, f"before it: {seen}")
check(raises(ValueError, lambda: render3d.Fog(5, 5)), "fog that ends where it begins")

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

def texture_seen(texture, across=(-0.75, -0.25, 0.25, 0.75), up=(0.5, -0.5)):
    """The colors on the square, in rows from its top."""
    renderer = view.begin()
    renderer.draw(square, texture=texture, lit=False)
    # (the square is 2 wide, and 5 away 48 lines are 2 * 5 * tan(0.5) high)
    pixels_per_unit = 48 / (10 * math.tan(0.5))
    return [view.at(int(32 + x * pixels_per_unit), int(24 - y * pixels_per_unit)) for y in up for x in across]


# four pixels wide and two high: red, green, blue, white over their opposites
wide = [(255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 255), (0, 255, 255), (255, 0, 255), (255, 255, 0), (0, 0, 0)]
eight = b"".join(bytes(c) + b"\xff" for c in wide)
check(texture_seen(render3d.Texture(4, 2, eight)) == wide, "a texture that is wider than high")
tall = render3d.Texture(2, 4, eight)
check((tall.width, tall.height) == (2, 4), "its size")
check(texture_seen(tall, (-0.5, 0.5), (0.75, 0.25, -0.25, -0.75)) == wide, "one that is higher than wide")
# what is opaque enough is there, also what has the color that means a hole
alphas = b"".join(bytes(c) for c in ((255, 0, 0, 127), (255, 0, 0, 128), (255, 0, 255, 255), (255, 0, 255, 0)))
found = texture_seen(render3d.Texture(2, 2, alphas, holes=True), (-0.5, 0.5))
check(found[0] == found[3] == (0, 0, 255) and found[1] == (255, 0, 0), f"half opaque: {found}")
check(found[2][0] == 255 and found[2][1] == 0 and found[2][2] >= 240, f"magenta that is there: {found[2]}")
check(texture_seen(render3d.Texture(2, 2, bytearray(four)), (-0.5, 0.5))[0] == (255, 0, 0), "from a bytearray")
check(texture_seen(render3d.Texture(2, 2, memoryview(four)), (-0.5, 0.5))[0] == (255, 0, 0), "from a memoryview")

# with a palette: the same eight colors, by their numbers of 8 bits or of 4
numbers, halves = bytes(range(8)), bytes((0x01, 0x23, 0x45, 0x67))
for indexed in (render3d.Texture(4, 2, numbers, palette=eight), render3d.Texture(4, 2, halves, palette=eight, bits=4)):
    check((indexed.width, indexed.height) == (4, 2), "the size of a texture with a palette")
    check(texture_seen(indexed) == wide, "a texture with a palette")
    # (the background is blue)
    clear = b"".join(bytes(c) + bytes((127 if i in (1, 6) else 128,)) for i, c in enumerate(wide))
    found = texture_seen(indexed.with_palette(clear))
    check(found == [(0, 0, 255) if i in (1, 6) else c for i, c in enumerate(wide)], f"colors that are left out: {found}")
    check(texture_seen(indexed.with_palette(bytes((8, 8, 8, 255)) + eight[4:])) == [(8, 8, 8)] + wide[1:], "another first color")
    check(texture_seen(indexed) == wide, "and it is still as it was")
    check(texture_seen(indexed.with_palette(eight[:8])) == wide[:2] + [(0, 0, 0)] * 6, "colors that there are not are black")
changing, palette = bytearray(numbers), bytearray(eight)
indexed = render3d.Texture(4, 2, changing, palette=memoryview(palette))
changing[0], palette[4] = 5, 9
check(texture_seen(indexed) == wide, "its indices and colors are its own")
dot = render3d.Texture(1, 1, b"\x1f", palette=eight, bits=4)
check(texture_seen(dot) == [wide[1]] * 8, "a single pixel of 4 bits")
r = view.begin()
r.draw(square, texture=render3d.Texture(16, 16, bytes(256), palette=bytes((255, 0, 0, 255))), lit=False)
others = [render3d.Texture(16, 16, bytes(256), palette=bytes((0, 255, 0, 255))) for _ in range(200)]
gc.collect()
check(view.at(32, 24) == (255, 0, 0), "a texture with a palette is kept until the picture is made")
del others
for what, wrong in {
    "too few indices": lambda: render3d.Texture(4, 2, numbers[1:], palette=eight),
    "too many": lambda: render3d.Texture(4, 2, numbers, palette=eight, bits=4),
    "no colors": lambda: render3d.Texture(4, 2, numbers, palette=b""),
    "17 colors for 4 bits": lambda: render3d.Texture(4, 2, halves, palette=bytes(68), bits=4),
    "5 bits": lambda: render3d.Texture(4, 2, numbers, palette=eight, bits=5),
    "4 bits without a palette": lambda: render3d.Texture(4, 2, eight, bits=4),
    "holes": lambda: render3d.Texture(4, 2, numbers, palette=eight, holes=True),
    "three pixels": lambda: render3d.Texture(3, 1, bytes(3), palette=eight),
    "other colors without a palette": lambda: tall.with_palette(eight),
}.items():
    check(raises(ValueError, wrong), f"no texture: {what}")

# --- what can be seen through ------------------------------------------------------------

Blend = render3d.Blend


def through(*things, x=0, y=0):
    """The color of some squares, one before the other, over the blue background."""
    renderer = view.begin()
    for z, thing in things:
        renderer.draw(square, collision.Frame3f((0, 0, z)), lit=False, **thing)
    pixels_per_unit = 48 / (10 * math.tan(0.5))
    return view.at(int(32 + x * pixels_per_unit), int(24 - y * pixels_per_unit))


def about(color, *want):
    return all(abs(a - b) <= 9 for a, b in zip(color, want))


half_red, half_green = (dict(color=c, blend=Blend.Mix, opacity=0.5) for c in (RED, GREEN))
check(about(through((0, half_red)), 128, 0, 128), f"half of red: {through((0, half_red))}")
check(about(through((0, {**half_red, "opacity": 0.25})), 64, 0, 191), "a quarter of it")
check(through((0, {**half_red, "blend": Blend.Add, "opacity": 1})) == (255, 0, 255), "red that is added")
check(through((0, {**half_red, "blend": Blend.Cover})) == (255, 0, 0), "it hides what is behind it")
# (the nearest one last, whichever is drawn first)
for things in (((0, half_red), (0.5, half_green)), ((0.5, half_green), (0, half_red))):
    check(about(through(*things), 64, 128, 64), f"two of them: {through(*things)}")
check(about(through((0, half_red), (0.5, {"color": GREEN})), 0, 255, 0), "behind something")
check(about(through((0, {"color": GREEN}), (0.5, half_red)), 128, 128, 0), "in front of it")
r = view.begin()
for opacity in (0, -1, math.nan):
    check(r.draw(square, blend=Blend.Mix, opacity=opacity) is False, f"nothing of it: {opacity}")
check(r.draw(square, blend=Blend.Mix, opacity=0.1) is True, "a little of it")
soft = render3d.Texture(2, 1, bytes((0, 1)), palette=bytes((255, 0, 0, 64, 255, 0, 0, 192)))
check(about(through((0, dict(texture=soft, blend=Blend.Mix)), x=-0.5), 64, 0, 191), "a color that is a quarter opaque")
check(about(through((0, dict(texture=soft, blend=Blend.Mix)), x=0.5), 191, 0, 64), "and one that is three quarters")
check(through((0, dict(texture=soft)), x=-0.5) == (0, 0, 255), "without that it is left out")
check(through((0, dict(texture=soft)), x=0.5) == (255, 0, 0), "or not")
check(raises(TypeError, lambda: r.draw(square, blend=1)), "a number as a blend")

# many textures that nothing keeps but the picture: none may be where another one was
r = view.begin()
for i in range(40):
    r.draw(square, collision.Frame3f((0, 0, 0.001 * i)), lit=False,
           texture=render3d.Texture(16, 16, bytes((255 if i == 39 else 0, 255 if i < 39 else 0, 0, 255)) * 256))
others = [render3d.Texture(16, 16, bytes((0, 0, 255, 255)) * 256) for _ in range(200)]
check(view.at(32, 24) == (255, 0, 0), "a texture is kept until the picture is made")
del others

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
check(left[0] > 180 and left[1] < 70 and right[1] > 180 and right[0] < 70, f"colors of vertices: {left}, {right}")

# what a mesh is made of comes out again, and its normals are what the light looks at
half = math.sqrt(0.5)
for normal, lightness in (((0, 0, 1), 255), ((half, 0, half), 180), ((0, 0, -1), 0)):
    lit = render3d.Mesh(square.vertices, square.triangles, normals=[normal] * 4)
    r = view.begin(light=(0, 0, 1), ambient=0)
    r.draw(lit)
    check(abs(view.at(32, 24)[0] - lightness) <= 6, f"a normal {normal}: {view.at(32, 24)}")
check(square.vertices[0] == (-1, 1, 0) and square.triangles == [0, 1, 2, 0, 2, 3], "vertices and triangles")
check(square.normals == [(0, 0, 1)] * 4 and square.places == [(0, 0), (0, 1), (1, 1), (1, 0)], "normals and places")
check(square.colors is None and colored.colors == [RED, RED, GREEN, GREEN], "colors")
ball = render3d.make_ball(1)
again = render3d.Mesh(ball.vertices, ball.triangles, normals=ball.normals, places=ball.places,
                      colors=[RED] * len(ball.vertices))
r = view.begin()
r.draw(ball, color=RED)
first = r.picture()
r = view.begin()
r.draw(again)
check(r.picture() == first, "a ball that is made again, with colors")

# --- the camera, and what is not said ----------------------------------------------------


def seen(camera=None, frame=None, mesh=box, renderer=None, begin=None, **draw):
    """A picture of the box."""
    renderer = renderer or view.renderer
    renderer.begin(camera or view.camera, **(begin or {}))
    renderer.draw(mesh, frame, **draw)
    return renderer.picture()


def width_of(picture, y=24):
    """How many pixels of a line are not the background."""
    return sum(picture[3 * (64 * y + x) : 3 * (64 * y + x) + 3] != b"\0\0\xff" for x in range(64))


wide_view = seen(render3d.Camera((0, 0, 5), (0, 0, 0), field_of_view=1.5))
# at 4 from the camera the box is 2 wide, and there are 48 lines for 2 * 4 * tan(field of view / 2)
check(abs(width_of(seen()) - 48 / (4 * math.tan(0.5))) <= 1.5, "how large the box is")
check(abs(width_of(wide_view) - 48 / (4 * math.tan(0.75))) <= 1.5, "a wide field of view")
check(width_of(seen(render3d.Camera((0, 0, 5), (0, 0, 0), furthest=3.9))) == 0, "further than the furthest")
check(width_of(seen(render3d.Camera((0, 0, 5), (0, 0, 0), nearest=6.1))) == 0, "nearer than the nearest")
bar = render3d.make_box((1, 0.1, 0.1))
check(width_of(seen(mesh=bar)) > 15 and width_of(seen(render3d.Camera((0, 0, 5), (0, 0, 0), up=(1, 0, 0)), mesh=bar)) < 6,
      "which way is up")
camera = render3d.Camera((1, 2, 3), (1, 2, 0), field_of_view=0.7, nearest=0.5, furthest=50)
check(collision.are_apart(collision.Ball3f(), camera.frame, collision.Ball3f((1, 2, 3)), collision.Frame3f(), -1e-6)
      and abs(camera.field_of_view - 0.7) < 1e-6 and (camera.nearest, camera.furthest) == (0.5, 50), "a camera")

# what is not said is as in C++
turned = collision.Frame3f(rotation=(0.9, 0.3, 0.3, 0.1))
said = dict(texture=None, color=0xFFFF, lit=True, two_sided=False)
light = dict(light=(0.4, 0.8, 0.45), ambient=0.35)
check(seen(frame=turned) == seen(frame=turned, begin=light, **said), "the defaults of a picture")
check(seen(mesh=square, frame=collision.Frame3f(rotation=(0, 0, 1, 0))) == seen(frame=collision.Frame3f((0, 0, 99))),
      "one side by default")
check(render3d.Renderer().width == 320 and render3d.Renderer().height == 240, "the default size")
black = render3d.Renderer(64, 48, background=None)
check(seen(renderer=black, frame=collision.Frame3f((0, 0, 99))) == bytes(3 * 64 * 48), "no background")
# (and what is in one strip is not to be seen in others)
black = render3d.Renderer(64, 48, strip_height=5, background=None)
black.begin(view.camera)
black.draw(square, collision.Frame3f((0, 1.8, 0)), color=RED, lit=False)
red = bytes(v for i in range(black.strips) for pixel in struct.unpack(f"<{64 * black.lines(i)}H", black.render(i))
            for v in ((255, 0, 0) if pixel == RED else (0, 0, 0)))
check(0 < sum(red) < 255 * 64 * 24, "a part of the picture is red")
check(all(black.picture(threads=n) == red for n in (0, 1, 1, 2, 3, 10)), "no background round it")

# --- shapes, with everything that they take ----------------------------------------------


def box_round(mesh):
    """The smallest box round it: its lowest and highest corner."""
    return tuple(tuple(round(f(v[i] for v in mesh.vertices), 3) for i in range(3)) for f in (min, max))


check(box_round(render3d.make_box((1, 2, 3), center=(1, 0, -1))) == ((0, -2, -4), (2, 2, 2)), "a box somewhere")
check(max(p[0] for p in render3d.make_box((1, 1, 1), repeat=3).places) == 3, "a texture three times on each side")
check(box_round(render3d.make_ball(2, center=(1, 0, 0), around=32)) == ((-1, -2, -2), (3, 2, 2)), "a ball somewhere")
check(len(render3d.make_ball(1, around=32).vertices) > 3 * len(ball.vertices), "a rounder ball")
low, high = box_round(render3d.make_capsule((0, 0, 0), (0, 1, 0), 0.5))
check((low[1], high[1]) == (-0.5, 1.5) and high[0] <= 0.5 and high[0] > 0.45, f"a capsule: {low}, {high}")
check(len(render3d.make_capsule((0, 0, 0), (0, 1, 0), 0.5).vertices)
      == len(render3d.make_shape(collision.Capsule3f((0, 0, 0), (0, 1, 0), radius=0.5)).vertices), "as round as its shape")
floor = render3d.make_floor(3, 5, repeat=4)
check(box_round(floor) == ((-3, 0, -5), (3, 0, 5)) and max(p[0] for p in floor.places) == 4, "a floor")
tiny = render3d.Renderer(64, 48, max_triangles=1)
tiny.begin(view.camera)
check(not tiny.draw(ball) or tiny.counts.left_out > 0, "what there is no room for is left out")
check(tiny.counts.left_out > 0, "and counted")
r = view.begin()
r.draw(ball)
r.draw(ball, collision.Frame3f((0, 0, 50)))
c = r.counts
check((c.meshes, c.meshes_drawn, c.triangles, c.left_out) == (2, 1, len(ball.triangles) // 3, 0)
      and 0 < c.triangles_drawn < c.triangles and c.vertices == len(ball.vertices), "all counts")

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
check(len(render3d.make_floor(3, 3, pieces=2).triangles) == 24, "a floor of four squares")

# --- pictures ----------------------------------------------------------------------------

data = png_of(2, 2, four)
info = png.info(data)
check((info.width, info.height, info.transparent) == (2, 2, True), "png.info")
check(png.decode(data) == (2, 2, four), "png.decode")
check(png.decode(png_of(4, 2, eight)) == (4, 2, eight), "one that is wider than high")
check(png.decode(bytearray(data)) == png.decode(memoryview(data)) == (2, 2, four), "from other kinds of bytes")
# with a palette: the numbers of the colors, and what an image takes
indexed_png = png_of(4, 2, numbers, 3, b"".join(bytes(c) for c in wide), bytes((255, 0, 128)))
found = png.decode_indices(indexed_png)
check(found[:3] == (4, 2, numbers), f"png.decode_indices: {found}")
seen = [tuple(found[3][i : i + 4]) for i in range(0, len(found[3]), 4)]
check(seen == [(*c, (255, 0, 128)[i] if i < 3 else 255) for i, c in enumerate(wide)], f"its palette: {seen}")
check(png.decode(indexed_png)[2] == found[3], "which are the colors of its pixels")
check(texture_seen(render3d.Texture(*found[:3], palette=found[3]))[0] == wide[0], "as a texture")
view_2d = render2d.Renderer(4, 2, background=None)
view_2d.begin()
view_2d.draw(render2d.Image(*found[:3], palette=eight), collision.Frame2f((2, 1)))
check(view_2d.picture() == b"".join(bytes(c) for c in wide), "as an image, with colors that are all opaque")
odd = png_of(3, 1, bytes((0, 1, 2)), 3, bytes((255, 0, 0, 0, 255, 0)), bytes((255, 128, 0, 7)))  # (two colors, and how opaque four are)
check(png.decode(odd)[2] == png.decode_indices(odd)[3][:12], "how opaque a color is that there is not")
check(png.decode_indices(data) is None, "a picture without a palette")
for wrong in (b"something else", data[:-20], indexed_png[:-20]):
    check(raises(ValueError, lambda: png.decode_indices(wrong)), "no picture to decode")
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
check(counts.vertices == sum(p.vertices for p in rocket.parts) == 333, "how many vertices")
check(15000 < counts.bytes < 30000, f"how much memory: {counts.bytes}")
check(nozzle.color == render3d.rgb565(98, 100, 107) and body.color == 0xFFFF, f"a part's color: {nozzle.color:#x}")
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
check(gltf.load(path.read_bytes(), largest_texture=8).counts.bytes < counts.bytes - 7000, "a small texture")
# textures with a palette: the memory without that of the shapes
plain = gltf.load(path.read_bytes(), largest_texture=64).counts.bytes
eight_bits, four_bits = (plain - gltf.load(path.read_bytes(), largest_texture=64, texture_bits=b).counts.bytes for b in (8, 4))
check(four_bits == 2 * 64 * 64 - (64 * 64 // 2 + 32), f"a texture with 16 colors: {four_bits} bytes less")
check(eight_bits in (four_bits, 2 * 64 * 64 - (64 * 64 + 512)), f"one with up to 256: {eight_bits} bytes less")
for bits in (0, 5, 32):
    check(raises(ValueError, lambda: gltf.load(path.read_bytes(), texture_bits=bits)), f"textures of {bits} bits")
check(gltf.load_file(path, texture_bits=4).counts.textures == 1, "a file by its path")
small = gltf.load(path.read_bytes(), largest_picture=16)
check(small.counts.pictures_left_out == 1 and not small.parts[0].textured, "a picture that is too large")
check(gltf.load(bytearray(path.read_bytes())).half == gltf.load(path.read_bytes()).half, "from a bytearray")
r = view.begin()
r.draw(rocket, collision.Frame3f((-1.5, 0, 0)))
moved = r.picture()
check(moved != pictures[0] and view.at(60, 24) == (0, 0, 255) and view.at(16, 24) != (0, 0, 255), "a model elsewhere")
# a part keeps its model, and a picture what is in it
part = gltf.load(path.read_bytes()).parts[0]
r = view.begin()
r.draw(gltf.load(path.read_bytes(), to_middle=True, largest_texture=64))
gc.collect()
others = [render3d.Texture(64, 64, bytes((0, 0, 255, 255)) * 64 * 64) for _ in range(200)]
more = [gltf.load(path.read_bytes(), scale=0.1 + 0.01 * i, largest_texture=64) for i in range(10)]
check(part.name == "body" and part.vertices > 0 and part.triangles == 182, "a part without its model")
check(r.picture() == pictures[0], "a picture of a model that nothing else keeps")
del more, others


# several threads make the same picture, whatever its size is
for width, height, lines, swap in ((64, 48, 10, False), (333, 257, 7, True), (900, 700, 64, False), (50, 1, 1, True)):
    large = render3d.Renderer(width, height, strip_height=lines, swap_bytes=swap, max_vertices=20000,
                              max_triangles=20000)
    large.begin(view.camera, light=(1, 2, 3))
    for i in range(30):
        large.draw(rocket, collision.Frame3f((math.sin(i), math.cos(2 * i), -i / 9)))
    alone = large.picture(threads=1)
    check(len(alone) == 3 * width * height, f"a picture of {width} x {height}")
    check(all(large.picture(threads=n) == alone for n in (0, 2, 3, 8, 1000)), f"{width} x {height} with more threads")
    with ThreadPoolExecutor(4) as pool:
        strips = b"".join(pool.map(large.render, range(large.strips)))
    colors = (strips[i] << 8 | strips[i + 1] if swap else strips[i + 1] << 8 | strips[i]
              for i in range(0, len(strips), 2))
    check(alone == bytes(v for c in colors
                         for v in ((c >> 11) * 255 // 31, (c >> 5 & 63) * 255 // 63, (c & 31) * 255 // 31)),
          f"strips of {width} x {height} from threads of python")

# others go on while one is made: this one is never kept waiting for most of the time that it takes.
# (The computer may do so if it has a lot else to do, so it may take a few times.)
large = render3d.Renderer(2048, 2048, strip_height=2048)
large.begin(view.camera)
for i in range(60):
    large.draw(square, collision.Frame3f((0, 0, 0.01 * i)), texture=render3d.Texture(1, 1, bytes(4)))


def longest_wait(make):
    """How long this thread had to wait while another made a picture, and how long that took."""
    took = []

    def make_one():
        start = time.perf_counter()
        make()
        took.append(time.perf_counter() - start)

    maker = threading.Thread(target=make_one)
    last, longest = time.perf_counter(), 0
    maker.start()
    while not took:
        now = time.perf_counter()
        last, longest = now, max(longest, now - last)
    maker.join()
    return longest, took[0]


for name, make in (("picture()", lambda: large.picture(threads=1)), ("render()", lambda: large.render(0))):
    waits = []
    while len(waits) < 20 and not any(longest < took / 3 for longest, took in waits):
        waits.append(longest_wait(make))
    check(any(longest < took / 3 for longest, took in waits), f"python goes on during {name}: {waits}")

# The next picture waits until the one before is made, since that looks at its textures: these are
# beside each other, so that each is looked at, and nothing else keeps them.


def textures(color):
    return [render3d.Texture(256, 256, bytes((color, i, 0, 255)) * 65536) for i in range(64)]


def many_squares():
    large.begin(view.camera)
    for i, texture in enumerate(textures(255)):
        large.draw(square, collision.Frame3f((i % 8 - 3.5, i // 8 - 3.5, -5)), texture=texture, lit=False)


many_squares()
expected = large.render(0)
check(len(set(zip(expected[::2], expected[1::2]))) >= 16, "each has another texture")
start = time.perf_counter()
large.render(0)
took = time.perf_counter() - start
many_squares()
for make in (lambda: large.render(0), lambda: large.picture(threads=1)):
    expected = make()
    for i in range(5):
        many_squares()
        found = []
        maker = threading.Thread(target=lambda into, how: into.append(how()), args=(found, make))
        maker.start()
        time.sleep(took * i / 5)
        large.begin(view.camera)
        others = textures(0)  # where those of the picture were, if they are gone
        maker.join()
        nothing = found[0] == bytes(len(expected))  # (it was begun before)
        check(nothing or found[0] == expected, "a picture is made to its end before the next one begins")
    many_squares()
del others


def share_of_time(*what_others_do):
    """How much of the time this thread goes on while others do that, again and again."""
    is_over = threading.Event()

    def until_the_end(what):
        while not is_over.is_set():
            what()

    others = [threading.Thread(target=until_the_end, args=(what,)) for what in what_others_do]
    for other in others:
        other.start()
    went_on, last = 0, time.perf_counter()  # (it can take long until they have begun)
    start = last
    while last < start + 0.15:
        now = time.perf_counter()
        went_on += now - last if now - last < 0.001 else 0  # (else it had to wait)
        last = now
    is_over.set()
    for other in others:
        other.join()
    return went_on / (last - start)


def a_picture():
    large.picture(threads=1)


def the_next():
    large.begin(view.camera)


# Who waits for a picture, to begin the next one, does not keep others from going on: they get at
# least half as far as when nobody waits, however busy the computer is. (They take turns of 0.2 ms
# here and not of 5 ms, so that it is seen who waits.)
turns = sys.getswitchinterval()
sys.setswitchinterval(0.0002)
shares = []
while len(shares) < 10 and not any(share > 0.5 * alone for share, alone in shares):
    shares.append((share_of_time(a_picture, the_next), share_of_time(a_picture)))
sys.setswitchinterval(turns)
check(any(share > 0.5 * alone for share, alone in shares), f"python goes on while begin() waits: {shares}")

# and what they do to the same renderer waits for its turn, and does no harm
failed = []


def in_a_thread(what):
    try:
        for i in range(60):
            what(i)
    except Exception as error:
        failed.append(error)


def another_scene(i):
    large.begin(view.camera)
    for k in range(5):
        large.draw(rocket, collision.Frame3f((k - 2, 0, 0)))
        large.draw(square, texture=render3d.Texture(64, 64, bytes((i, k, 0, 255)) * 64 * 64))


large = render3d.Renderer(200, 150, strip_height=16, max_vertices=20000, max_triangles=20000)
makers = [threading.Thread(target=in_a_thread, args=(what,)) for what in (
    another_scene, another_scene, lambda i: large.begin(view.camera), lambda i: large.picture(threads=3),
    lambda i: large.render(i % large.strips), lambda i: large.picture())]
for maker in makers:
    maker.start()
for maker in makers:
    maker.join()
check(not failed, f"threads with one renderer: {failed}")
another_scene(1)
once = large.picture()
another_scene(1)
check(large.picture() == once and large.counts.left_out == 0, "and it is as good as before")

# more vertices than a microcontroller can have, in one mesh and in several
SIDE = 300
points = [(x / (SIDE - 1) * 3 - 1.5, y / (SIDE - 1) * 3 - 1.5, 0.1 * math.sin(x / 20))
          for y in range(SIDE) for x in range(SIDE)]


def squares(rows):
    """The triangles between that many rows of points."""
    return [i + k for y in range(rows - 1) for i in range(y * SIDE, y * SIDE + SIDE - 1)
            for k in (0, 1, SIDE + 1, 0, SIDE + 1, SIDE)]


field = render3d.Mesh(points, squares(SIDE), colors=[render3d.rgb565(i % 251, i // 353, 99) for i in range(SIDE**2)])
large = render3d.Renderer(160, 120, max_vertices=100000, max_triangles=200000)
large.begin(view.camera)
check(large.draw(field, lit=False) and large.counts.left_out == 0, "a mesh of 90000 vertices")
check(large.counts.vertices == SIDE**2 and max(field.triangles) == SIDE**2 - 1, "all of them")
whole = large.picture()
large.begin(view.camera)
for first, rows in ((0, 100), (99, 100), (198, 102)):
    large.draw(render3d.Mesh(points[first * SIDE : (first + rows) * SIDE], squares(rows),
                             colors=field.colors[first * SIDE : (first + rows) * SIDE]), lit=False)
check(large.picture() == whole and large.counts.vertices == (SIDE + 2) * SIDE, "the same from three of them")
numbers = struct.pack(f"<{3 * SIDE**2}f", *(v for p in points for v in p))
corners = struct.pack(f"<{6 * (SIDE - 1) ** 2}I", *field.triangles)
text = ('{"asset":{"version":"2.0"},"nodes":[{"mesh":0}],"meshes":[{"primitives":[{"attributes":{"POSITION":0},'
        '"indices":1}]}],"accessors":[{"bufferView":0,"componentType":5126,"count":%d,"type":"VEC3"},'
        '{"bufferView":1,"componentType":5125,"count":%d,"type":"SCALAR"}],"bufferViews":[{"buffer":0,"byteLength":%d},'
        '{"buffer":0,"byteOffset":%d,"byteLength":%d}],"buffers":[{"byteLength":%d}]}'
        % (SIDE**2, len(corners) // 4, len(numbers), len(numbers), len(corners), len(numbers + corners))).encode()
text += b" " * (-len(text) % 4)
file = struct.pack("<4sII", b"glTF", 2, 28 + len(text + numbers + corners))
file += struct.pack("<I4s", len(text), b"JSON") + text
file += struct.pack("<I4s", len(numbers + corners), b"BIN\0") + numbers + corners
model = gltf.load(file)
check(model.counts.vertices == SIDE**2 and model.counts.triangles == 2 * (SIDE - 1) ** 2, "a model as large")
large.begin(view.camera)
check(large.draw(model) and large.counts.vertices == SIDE**2 and large.counts.left_out == 0, "is drawn as well")


def glb(picture, kind, name="W\\u00fcrfel", version="2.0", mode=4, look=""):
    """A square with a picture on it."""
    numbers = struct.pack("<12f", -1, 1, 0, -1, -1, 0, 1, -1, 0, 1, 1, 0) + struct.pack("<8f", 0, 0, 0, 1, 1, 1, 1, 0)
    numbers += struct.pack("<6H", 0, 1, 2, 0, 2, 3)
    text = (
        '{"asset":{"version":"%s"},"nodes":[{"mesh":0,"name":"%s"}],"meshes":[{"primitives":[{"mode":%d,"attributes":'
        '{"POSITION":0,"TEXCOORD_0":1},"indices":2,"material":0}]}],"materials":[{"pbrMetallicRoughness":'
        '{"baseColorTexture":{"index":0}%s},"extensions":{"KHR_materials_unlit":{}}}],"textures":[{"source":0}],'
        '"images":[{"bufferView":3,"mimeType":"%s"}],"accessors":['
        '{"bufferView":0,"componentType":5126,"count":4,"type":"VEC3"},'
        '{"bufferView":1,"componentType":5126,"count":4,"type":"VEC2"},'
        '{"bufferView":2,"componentType":5123,"count":6,"type":"SCALAR"}],"bufferViews":['
        '{"buffer":0,"byteLength":48},{"buffer":0,"byteOffset":48,"byteLength":32},'
        '{"buffer":0,"byteOffset":80,"byteLength":12},{"buffer":0,"byteOffset":92,"byteLength":%d}],'
        '"buffers":[{"byteLength":%d}]}' % (version, name, mode, look, kind, len(picture), 92 + len(picture))
    ).encode("utf-8", "surrogateescape")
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


seen_corners = [(255, 0, 0), (0, 255, 0), (0, 0, 0), (255, 255, 255)]
model = gltf.load(glb(data, "image/png"))
check(corners(model) == seen_corners, "a PNG in a model")
check(model.parts[0].name == "Würfel", "a name with an umlaut")
check(model.parts[0].blend == render3d.Blend.Cover and model.parts[0].opacity == 1, "nothing can be seen through it")
# (before blue, of which there is half left where it is half as opaque)
glass = gltf.load(glb(data, "image/png", look=',"baseColorFactor":[1,1,1,0.5]},"alphaMode":"BLEND","extras":{'))
check(glass.parts[0].blend == render3d.Blend.Mix and glass.parts[0].opacity == 0.5, "glass")
of_glass = [(r // 2, g // 2, (b + 255) // 2) for r, g, b in seen_corners]
of_glass[2] = (0, 0, 255)  # (a hole)
check(all(abs(a - b) <= 8 for one, other in zip(corners(glass), of_glass) for a, b in zip(one, other)), "glass is mixed")
# names are text, whatever a file has there (an emoji is often written as two halves)
for name, is_so in (("\\ud83d\\ude80", "\U0001f680"), ("\U0001f680", "\U0001f680"), ("\\ud83d", "\ufffd"), ("a\udcff", "a\ufffd")):
    part = gltf.load(glb(data, "image/png", name)).parts[0]
    check(part.name == is_so and is_so in repr(part), f"a name: {part.name!r}")
asked = []


def decode_other(picture):
    asked.append(picture)
    return (2, 2, four) if picture == b"a JPEG" else None


model = gltf.load(glb(b"a JPEG", "image/jpeg"), decode_picture=decode_other)
check(asked == [b"a JPEG"] and corners(model) == seen_corners, "a picture that python decodes")
model = gltf.load(glb(b"not one", "image/jpeg"), decode_picture=decode_other)
check(model.counts.pictures_left_out == 1 and not model.parts[0].textured, "one that it does not know")
check(gltf.load(glb(b"a JPEG", "image/jpeg")).counts.pictures_left_out == 1, "without such a function")
check(raises(ValueError, lambda: gltf.load(glb(b"a JPEG", "x"), decode_picture=lambda p: (3, 3, four))),
      "a picture that is not as large as it is said to be")
for wrong in (5, (2, 2), (2.5, 2, four), (2, 2, "text"), "abc", (2, 2, four, 1)):
    check(raises(TypeError, lambda: gltf.load(glb(b"a JPEG", "x"), decode_picture=lambda p: wrong)),
          f"decode_picture returns {wrong!r}")
for kind in (bytearray, memoryview):
    model = gltf.load(glb(b"a JPEG", "x"), decode_picture=lambda p: (2, 2, kind(four)))
    check(corners(model) == seen_corners, f"decode_picture returns a {kind.__name__}")
check(raises(ZeroDivisionError, lambda: gltf.load(glb(b"a JPEG", "x"), decode_picture=lambda p: 1 // 0)),
      "an error in such a function")

# --- what cannot be read, or makes no sense ----------------------------------------------

check(raises(ValueError, lambda: gltf.load(b"")), "no data")
check(raises(ValueError, lambda: gltf.load(b"something else, which is long enough")), "no glTF")
check(raises(ValueError, lambda: gltf.load(path.read_bytes()[:5000])), "a file that is cut off")
check(raises(MemoryError, lambda: gltf.load(path.read_bytes(), most_bytes=1000)), "more than it may take")
check(raises(ValueError, lambda: gltf.load(glb(data, "image/png", version="1.0"))), "an old file")
check(raises(ValueError, lambda: gltf.load(glb(data, "image/png", mode=0))), "only points")
needs = path.read_bytes().replace(b'"asset"', b'"extensionsRequired":["KHR_draco_mesh_compression"],"asset"', 1)
needs = needs[:8] + struct.pack("<I", len(needs)) + struct.pack("<I", struct.unpack("<I", needs[12:16])[0]
                                                               + len(needs) - len(path.read_bytes())) + needs[16:]
check(raises(ValueError, lambda: gltf.load(needs)), "one that needs an extension")
for scale in (0, math.nan, math.inf, 1e30):
    check(raises(ValueError, lambda: gltf.load(path.read_bytes(), scale=scale)), f"a scale of {scale}")
mirrored = gltf.load(path.read_bytes(), scale=-1, largest_texture=64)
r = view.begin()
check(r.draw(mirrored) and r.counts.triangles_drawn > 100, "a mirrored model")


def error_of(call):
    """The error that it raises."""
    try:
        call()
    except Exception as error:
        return error
    return None


def open_and_close(name):
    with open(name, "rb"):
        pass


with tempfile.TemporaryDirectory() as folder:
    # a file that cannot be read says what open() does
    for what in (folder + "/nothing.glb", folder, pathlib.Path(folder) / "n\u00f6"):
        ours, theirs = error_of(lambda: gltf.load_file(what)), error_of(lambda: open_and_close(what))
        check(isinstance(ours, OSError) and type(ours) is type(theirs) and ours.errno == theirs.errno,
              f"{what}: {ours!r}, open(): {theirs!r}")
        # the same file, though on Windows it may be written with the other kind of slash
        names = [str(getattr(error, "filename", None)) for error in (ours, theirs)]
        check(pathlib.Path(names[0]) == pathlib.Path(names[1]) == pathlib.Path(what), f"{what}: the names are {names}")
    # one that needs another one
    text = ('{"asset":{"version":"2.0"},"nodes":[{"mesh":0}],"meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}],'
            '"accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3"}],'
            '"bufferViews":[{"buffer":0,"byteLength":36}],"buffers":[{"byteLength":36,"uri":"points.bin"}]}').encode()
    file = pathlib.Path(folder) / "model.gltf"
    file.write_bytes(text)
    error = error_of(lambda: gltf.load_file(file))
    check(isinstance(error, FileNotFoundError) and "refers to" in str(error), f"without its other file: {error!r}")
    check(isinstance(error_of(lambda: gltf.load(text)), ValueError), "bytes that need another file")
    (pathlib.Path(folder) / "points.bin").write_bytes(struct.pack("<9f", 0, 0, 0, 1, 0, 0, 0, 1, 0))
    check(gltf.load_file(file).counts.triangles == 1, "with it")

# which strips are not as they were
def changed(renderer):
    return [i for i in range(renderer.strips) if renderer.has_changed(i)]


def tetra(size):
    return render3d.Mesh([(size, size, size), (-size, -size, size), (-size, size, -size), (size, -size, -size)],
                         [0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3])


lazy = render3d.Renderer(64, 64, strip_height=16, background=0x7bef) # (not black, for the shadows)
eye = render3d.Camera((0, 0, 5), (0, 0, 0))
thing, small_one = tetra(1), tetra(0.3)
paint = render3d.Texture(2, 2, four)


def show(x, mesh=thing, **looks):
    lazy.begin(eye)
    lazy.draw(mesh, collision.Frame3f((x, 1, 0)), **looks)
    now = changed(lazy)
    lazy.picture()
    return now


check(changed(lazy) == [0, 1, 2, 3] and not lazy.has_changed(4), "at first all has changed")
first = show(0)
check(first == [0, 1, 2, 3], f"the first picture: {first}")
check(show(0) == [], "the same once more")
now = show(0.2)
check(0 < len(now) < 4, f"where something moves: {now}")
check(show(0.2, small_one) != [], "another mesh")
check(show(0.2, small_one, texture=paint) != [], "a texture")
check(show(0.2, small_one, texture=paint) == [], "the same texture")
lazy.forget()
check(show(0.2, small_one, texture=paint) == [0, 1, 2, 3], "all of it when that is forgotten")
# (each of these is gone when the next picture begins, and so the next one may be where it was. They are
# all as large, and mirrored, so that nothing but the pixels tells them apart)
def mirrored(i):
    x = 1 if i % 2 else -1
    return render3d.Mesh([(-x, 0, -1), (x, 0, -1), (x, 0, 1)], [0, 1, 2])


for what, draw in (("mesh", lambda i: lazy.draw(mirrored(i), lit=False, two_sided=True)),
                   ("texture", lambda i: lazy.draw(thing, texture=render3d.Texture(1, 1, bytes((255 * (i % 2), 90, 90, 255))))),
                   ("mesh of a shadow", lambda i: lazy.draw_shadow(mirrored(i), on=(0, -1.5, 0), two_sided=True))):
    for one_by_one in (False, True):
        missed = differ = 0
        before = None
        for i in range(200):
            lazy.begin(render3d.Camera((0, 2, 5), (0, 0, 0)), light=(0, 1, 0.3))
            draw(i)
            says = changed(lazy) != []
            now = b"".join(lazy.render(strip) for strip in range(lazy.strips)) if one_by_one else lazy.picture()
            differ += now != before
            missed += now != before and not says
            before = now
        check(differ == 200, f"a {what} in the place of another one: {differ} of 200 pictures were others")
        check(missed == 0, f"a {what} in the place of another one: missed {missed} times (strips: {one_by_one})")
rockets = [rocket, rocket]
for i, model in enumerate(rockets):
    lazy.begin(eye)
    lazy.draw(model)
    check((changed(lazy) == []) == (i == 1), "a model")
    lazy.picture()
check(raises(ValueError, lambda: render3d.Renderer(0, 10)), "a renderer without a size")
check(raises(ValueError, lambda: render3d.Renderer(max_vertices=2**24 + 1)), "one for too many vertices")
check(raises(ValueError, lambda: render3d.Camera((1, 2, 3), (1, 2, 3))), "a camera that looks nowhere")
check(raises(ValueError, lambda: render3d.Camera((0, 0, 1), (0, 0, 0), nearest=0)), "a camera with no nearest")
check(raises(ValueError, lambda: render3d.Texture(3, 2, bytes(24))), "a texture of three pixels")
check(raises(ValueError, lambda: render3d.Texture(2, 2, bytes(15))), "a texture with too few bytes")
check(raises(ValueError, lambda: render3d.Mesh([(0, 0, 0)] * 3, [0, 1, 3])), "a corner that is no vertex")
check(raises(ValueError, lambda: render3d.Mesh([(0, 0, 0)] * 3, [0, 1])), "two corners")
for wrong in (dict(colors=[1]), dict(normals=[(0, 0, 1)]), dict(places=[(0, 0)] * 4)):
    check(raises(ValueError, lambda: render3d.Mesh([(0, 0, 0)] * 3, [0, 1, 2], **wrong)), f"not one for each: {wrong}")
check(raises(ValueError, lambda: render3d.Mesh([(0, 0, 0)] * 3, [0, 1, 65536])), "a corner far beyond them")
check(raises(TypeError, lambda: render3d.Mesh([(0, 0, 0)] * 3, [0, 1, 2**32])), "one that is no number of a vertex")
check(raises(ValueError, lambda: view.renderer.picture(threads=-1)), "fewer than no threads")
check(raises(TypeError, lambda: render3d.make_shape(None)), "no shape")
check(raises(TypeError, lambda: view.begin().draw(None)), "nothing to draw")
for thing in (box, view.renderer, rocket, body, info, render3d.Texture(2, 2, four)):
    check(repr(thing).startswith("<"), f"repr: {thing!r}")

if failures:
    print(f"render3d: {failures} checks failed")
    sys.exit(1)
print("render3d: all checks passed")
