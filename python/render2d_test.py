"""Test of the bindings that draw in 2D: espp.render2d.

Checks through python: images and their parts, tile maps, the shapes of espp.collision, lines,
texts, rings, outlines, polylines and gradients, clipping, where they are and in which colors, the camera, the same picture from strips and as a whole,
what has changed (also when an image is gone and another one has its place), drawing over a picture
of espp.render3d, what is kept alive, and what cannot be made.

Exit code 0 on full pass, 1 on any failure.
"""

import gc
import math
import struct
import sys

import espp

collision, render2d, render3d = espp.collision, espp.render2d, espp.render3d
Frame = collision.Frame2f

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


R, G, B, W, K = (255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 255), (0, 0, 0)
RED, GREEN, BLUE = (render2d.rgb565(*c) for c in (R, G, B))
check((RED, GREEN, BLUE) == (0xF800, 0x07E0, 0x001F), "rgb565")

WIDTH, HEIGHT = 40, 30


def new(**config):
    renderer = render2d.Renderer(WIDTH, HEIGHT, **{"strip_height": 8, "background": BLUE, **config})
    renderer.begin()
    return renderer


def rgba(*colors):
    """Pixels, as an image takes them. None is one that is not there."""
    return b"".join(bytes((*c, 255)) if c else bytes(4) for c in colors)


def one(color, width=4, height=4):
    """An image of one color."""
    return render2d.Image(width, height, rgba(color) * (width * height))


class Seen:
    """A picture, by its pixels."""

    def __init__(self, picture, width=WIDTH):
        self.picture, self.width = picture, width

    def __getitem__(self, place):
        i = 3 * (self.width * place[1] + place[0])
        return tuple(self.picture[i : i + 3])

    def rows(self, x, y, width, height):
        return [[self[x + i, y + j] for i in range(width)] for j in range(height)]

    def box(self, color):
        """The first and the last column and row with a color."""
        found = [(i % self.width, i // self.width) for i in range(len(self.picture) // 3)
                 if self[i % self.width, i // self.width] == color]
        return found and tuple(f(p[i] for p in found) for f in (min, max) for i in (0, 1))


# --- the renderer ------------------------------------------------------------------------

r = new()
check((r.width, r.height, r.strips) == (40, 30, 4), "its size")
check([(r.first_line(i), r.lines(i)) for i in (0, 3, 4)] == [(0, 8), (24, 6), (0, 0)], "strips")
check(r.picture() == bytes(B) * (40 * 30), "nothing is drawn: the background")
default = render2d.Renderer()
check((default.width, default.height, default.strips) == (320, 240, 6), "the default size")
default.begin()
check(default.picture() == bytes(3 * 320 * 240), "which is black")

# --- images ------------------------------------------------------------------------------

# 3 wide and 2 high: red, green, white over black, nothing, red
small = render2d.Image(3, 2, rgba(R, G, W, K, None, R), holes=True)
check((small.width, small.height) == (3, 2), "the size of an image")
r = new()
check(r.draw(small, Frame((11.5, 6))) is True, "an image in the picture")
s = Seen(r.picture())
check(s.rows(9, 4, 5, 4) == [[B] * 5, [B, R, G, W, B], [B, K, B, R, B], [B] * 5], f"it: {s.rows(9, 4, 5, 4)}")
r = new()
r.draw(render2d.Image(3, 2, rgba(R, G, W, K, None, R)), Frame((11.5, 6)))
check(Seen(r.picture())[11, 6] == K, "without holes")
for flips, rows in (
    ({"flip_x": True}, [[W, G, R], [R, B, K]]),
    ({"flip_y": True}, [[K, B, R], [R, G, W]]),
    ({"flip_x": True, "flip_y": True}, [[R, B, K], [W, G, R]]),
):
    r = new()
    r.draw(small, Frame((11.5, 6)), **flips)
    check(Seen(r.picture()).rows(10, 5, 3, 2) == rows, f"an image with {flips}")
r = new()
r.draw(small, Frame((13, 12)), scale=2)
s = Seen(r.picture())
check([[s[10 + 2 * i, 10 + 2 * j] for i in range(3)] for j in range(2)] == [[R, G, W], [K, B, R]], "twice as large")
check(s.box(R) == (10, 10, 15, 13), f"all of it: {s.box(R)}")
r = new()
r.draw(small, Frame((11, 6.5), yaw=math.pi / 2))
# (a quarter turn clockwise: what was on the left is at the top)
check(Seen(r.picture()).rows(10, 5, 2, 3) == [[K, R], [B, G], [R, W]], f"turned: {Seen(r.picture()).rows(10, 5, 2, 3)}")
r = new()
r.draw(one(R), Frame((10, 10)), opacity=0.5)
half = Seen(r.picture())[10, 10]
check(110 < half[0] < 145 and 110 < half[2] < 145 and half[1] < 10, f"half transparent: {half}")
r = new()
check(r.draw(one(R)) and Seen(r.picture()).box(R) == (0, 0, 1, 1), "without a frame its middle is at the corner")
check(r.draw(one(R), Frame((-9, 5))) is False, "beside the picture")
check((r.counts.things, r.counts.drawn, r.counts.left_out) == (2, 1, 0), "counts")

sheet = render2d.Image(4, 2, rgba(R, R, G, G, W, W, K, K))
r = new()
r.draw(sheet.part(2, 0, 2, 1), Frame((5, 5.5)))
r.draw(sheet.part(1, 1, 2, 1).part(1, 0, 1, 1), Frame((8.5, 5.5)))
s = Seen(r.picture())
check((s.box(G), s.box(K)) == ((4, 5, 5, 5), (8, 5, 8, 5)), "parts of an image")
for wrong in ((3, 0, 2, 1), (0, 0, 0, 1), (-1, 0, 2, 1), (0, 1, 1, 2), (4, 0, 1, 1)):
    check(raises(ValueError, lambda: sheet.part(*wrong)), f"a part that is not in it: {wrong}")

data = rgba(R, G, W, K)
for kind in (bytearray, memoryview):
    r = new()
    r.draw(render2d.Image(2, 2, kind(data)), Frame((5, 5)))
    check(Seen(r.picture()).rows(4, 4, 2, 2) == [[R, G], [W, K]], f"from a {kind.__name__}")
changing = bytearray(data)
image = render2d.Image(2, 2, changing)
changing[:4] = bytes((0, 0, 0, 255))
r = new()
r.draw(image, Frame((5, 5)))
check(Seen(r.picture())[4, 4] == R, "its pixels are its own")

# what is opaque enough is there, also what has the color that means a hole
r = new()
alphas = bytes((255, 0, 0, 127, 255, 0, 0, 128, 255, 0, 255, 255, 255, 0, 255, 0))
r.draw(render2d.Image(4, 1, alphas, holes=True), Frame((6, 5.5)))
found = Seen(r.picture()).rows(4, 5, 4, 1)[0]
check(found[0] == found[3] == B and found[1] == R, f"half opaque: {found}")
check(found[2][0] == 255 and found[2][1] == 0 and found[2][2] >= 240, f"magenta that is there: {found[2]}")

for wrong in ((0, 1, b""), (2, 2, data[:-1]), (2, 2, data + b"1"), (-1, -1, rgba(R)), (40000, 1, bytes(160000))):
    check(raises(ValueError, lambda: render2d.Image(*wrong)), f"no image: {wrong[:2]}")
check(raises(TypeError, lambda: render2d.Image(1, 1, [255, 0, 0, 255])), "pixels that are no bytes")

# --- images with a palette ---------------------------------------------------------------

colors = rgba(R, G, W, K)
numbers = bytes((0, 1, 2, 3, 1, 0))  # 3 wide and 2 high
halves = bytes((0x01, 0x23, 0x10))
rows = [[R, G, W], [K, G, R]]


def seen_rows(image, width=3, height=2):
    renderer = new()
    renderer.draw(image, Frame((4 + width / 2, 4 + height / 2)))
    return Seen(renderer.picture()).rows(4, 4, width, height)


eight, four = render2d.Image(3, 2, numbers, palette=colors), render2d.Image(3, 2, halves, palette=colors, bits=4)
check(seen_rows(eight) == rows, f"indices of 8 bits: {seen_rows(eight)}")
check(seen_rows(four) == rows, f"indices of 4 bits: {seen_rows(four)}")
check((four.width, four.height) == (3, 2), "the size of an image with a palette")
check(seen_rows(render2d.Image(3, 1, b"\x01\x2f", palette=colors, bits=4), 3, 1) == [[R, G, W]], "an odd number of them")
for image in (eight, four):
    check(seen_rows(image.part(1, 0, 2, 2), 2) == [[G, W], [G, R]], "a part of one")
    check(seen_rows(image.part(1, 1, 2, 1).part(1, 0, 1, 1), 1, 1) == [[R]], "a part of a part")
    other = image.with_palette(rgba(W, K, G, R))
    check(seen_rows(other) == [[W, K, G], [R, K, W]], "the same with other colors")
    check(seen_rows(image) == rows, "and it is still as it was")
    check(seen_rows(image.part(1, 0, 2, 1).with_palette(rgba(W, K, G)), 2, 1) == [[K, G]], "a part with other colors")
    check(seen_rows(image.with_palette(rgba(W))) == [[W, K, K], [K, K, W]], "colors that there are not are black")
    clear = image.with_palette(bytes((255, 0, 0, 0, 0, 255, 0, 255, 255, 255, 255, 128, 0, 0, 0, 255)))
    first, second = seen_rows(clear)
    check(first[:2] == [B, G] and second == [K, G, B], f"a color that is left out: {first}, {second}")
    check(first[2][2] == 255 and all(110 < v < 145 for v in first[2][:2]), f"one that is half transparent: {first[2]}")
check(seen_rows(render2d.Image(2, 1, b"\xff\x00", palette=rgba(*[(i, 0, 0) for i in range(248)], *[W] * 8)), 2, 1)
      == [[W, (0, 0, 0)]], "the last of 256 colors")
for kind in (bytearray, memoryview):
    check(seen_rows(render2d.Image(3, 2, kind(numbers), palette=kind(colors))) == rows, f"from a {kind.__name__}")
changing, palette = bytearray(numbers), bytearray(colors)
image = render2d.Image(3, 2, changing, palette=palette)
changing[0] = 3
palette[:4] = bytes(4)
check(seen_rows(image) == rows, "its indices and colors are its own")
sheet = render2d.Image(4, 2, bytes((0, 0, 1, 1, 0, 0, 1, 1)), palette=colors)
r = new()
r.draw(render2d.TileMap(2, 1, bytes((1, 0)), sheet, tile_width=2, tile_height=2))
check(Seen(r.picture()).rows(0, 0, 4, 1) == [[G, G, R, R]], "tiles with a palette")
for what, wrong in {
    "too few indices": lambda: render2d.Image(3, 2, numbers[1:], palette=colors),
    "too many": lambda: render2d.Image(3, 2, numbers, palette=colors, bits=4),
    "no colors": lambda: render2d.Image(3, 2, numbers, palette=b""),
    "half a color": lambda: render2d.Image(3, 2, numbers, palette=colors + b"12"),
    "257 colors": lambda: render2d.Image(3, 2, numbers, palette=rgba(R) * 257),
    "17 for 4 bits": lambda: render2d.Image(3, 2, halves, palette=rgba(R) * 17, bits=4),
    "2 bits": lambda: render2d.Image(3, 2, numbers, palette=colors, bits=2),
    "0 bits": lambda: render2d.Image(3, 2, numbers, palette=colors, bits=0),
    "4 bits without a palette": lambda: render2d.Image(3, 2, rgba(R) * 6, bits=4),
    "holes": lambda: render2d.Image(3, 2, numbers, palette=colors, holes=True),
    "other colors without a palette": lambda: small.with_palette(colors),
    "17 other colors": lambda: four.with_palette(rgba(R) * 17),
}.items():
    check(raises(ValueError, wrong), f"no image: {what}")
check(raises(TypeError, lambda: eight.with_palette(None)), "no other colors at all")

# what has changed: also colors, and not when there are others that are the same
r = new()


def changed(image):
    r.begin(render2d.Camera())
    r.draw(image, Frame((6, 6)))
    now = [r.has_changed(i) for i in range(r.strips)]
    r.picture()
    return now


check(all(changed(eight)), "at first all is new")
for i in range(50):
    # (each of these is gone before the next one is made, and so may be where that one was)
    check(changed(eight.with_palette(rgba((i, 0, 0), G, W, K))) == [i % 8 == 0, False, False, False], f"color {i}")
check(changed(eight) == [True, False, False, False], "the first colors")
check(not any(changed(render2d.Image.with_palette(eight, colors))), "the same colors in another palette")

# what is drawn is kept
r = new()
for i in range(20):
    r.draw(render2d.Image(16, 1, bytes(range(16)), palette=rgba(*[(i, 255, 8 * k) for k in range(16)])), Frame((20, i + 0.5)))
trash = [render2d.Image(16, 1, bytes(16), palette=rgba(*[(i, 0, 0)] * 16)) for i in range(200)]
gc.collect()
s = Seen(r.picture())
check(all(s[x, y][1] == 255 for x in range(12, 28) for y in range(20)), "images that are gone already")
del trash

# --- tile maps ---------------------------------------------------------------------------

tiles = render2d.Image(4, 4, rgba(R, R, G, G, R, R, G, G, W, W, K, K, W, W, K, K))  # 4 tiles of 2 x 2


def shown(tile_map, *at, renderer=None, **how):
    """What is in the middle of the first tiles."""
    renderer = renderer or new()
    renderer.draw(tile_map, *at, **how)
    seen = Seen(renderer.picture())
    return [[seen[2 * i, 2 * j] for i in range(4)] for j in range(3)]


two = dict(tile_width=2, tile_height=2)
tile_map = render2d.TileMap(3, 2, bytes((0, 1, 2, 3, 9, 0)), tiles, **two)
check((tile_map.columns, tile_map.rows, tile_map.width, tile_map.height) == (3, 2, 6, 4), "the size of a map")
# (there is no tile with the number 9)
check(shown(tile_map) == [[R, G, W, B], [K, B, R, B], [B] * 4], f"a map: {shown(tile_map)}")
check(shown(tile_map, (2, 2)) == [[B] * 4, [B, R, G, W], [B, K, B, R]], "a map elsewhere")
check(shown(render2d.TileMap(3, 2, bytes((0, 1, 2, 3, 9, 0)), tiles, empty=0, **two))
      == [[B, G, W, B], [K, B, B, B], [B] * 4], "a number for nothing")
check(shown(render2d.TileMap(2, 1, bytes((0, 1)), tiles, repeat=True, **two), (2, 0))
      == [[G, R, G, R]] * 3, "a map that goes on for ever")
r = new()
r.draw(tile_map, scale=3)
check(Seen(r.picture()).box(G) == (6, 0, 11, 5), f"three times as large: {Seen(r.picture()).box(G)}")
flat = render2d.TileMap(1, 2, bytes((1, 2)), render2d.Image(4, 2, rgba(R, R, R, R, G, G, W, W)),
                       tile_width=2, tile_height=1)
check((flat.width, flat.height) == (2, 2), "tiles that are wider than high")
r = new()
r.draw(flat)
check(Seen(r.picture()).rows(0, 0, 3, 3) == [[R, R, B], [G, G, B], [B, B, B]], "which are all there")
wide = render2d.TileMap(1, 1, b"\1", render2d.Image(32, 16, rgba(R) * 256 + rgba(G) * 256))
check((wide.width, wide.height) == (16, 16), "tiles are 16 x 16 by default")
for wrong in ((3, 2, bytes(5)), (3, 2, bytes(7)), (0, 2, b""), (-1, -1, b"1"), (32767, 1, bytes(32767))):
    check(raises(ValueError, lambda: render2d.TileMap(*wrong, tiles, **two)), f"no map: {wrong[:2]}")
check(raises(ValueError, lambda: render2d.TileMap(1, 1, b"\0", tiles)), "a tile that is larger than the sheet")
check(raises(TypeError, lambda: render2d.TileMap(1, 1, b"\0", None)), "a map without a sheet")
for kind in (render2d.Image, render2d.TileMap):
    check(raises((RuntimeError, TypeError), lambda: new().draw(kind.__new__(kind))), f"{kind.__name__} without __init__")

# --- shapes and lines --------------------------------------------------------------------

for shape, box, area in (
    (collision.Ball2f(radius=6), (14, 9, 25, 20), math.pi * 36),
    (collision.Capsule2f((-6, 0), (6, 0), radius=3), (11, 12, 28, 17), 72 + math.pi * 9),
    (collision.Box2f((7, 4)), (13, 11, 26, 18), 14 * 8),
    (collision.Box2f((5, 4), center=(2, 0)), (17, 11, 26, 18), 80),
    (collision.Hull2f([(-8, 6), (8, 6), (0, -8)]), (12, 7, 27, 20), 112),
):
    r = new()
    check(r.draw(shape, Frame((20, 15)), color=RED) is True, f"{shape} is in the picture")
    picture = r.picture()
    s = Seen(picture)
    # (its rim is smooth, so it is as much red as it is large)
    much = sum(picture[::3]) / 255
    check(abs(much - area) < 0.02 * area + 1, f"{shape}: {much} instead of {area}")
    left, top, right, bottom = s.box(R)
    check(all(abs(a - b) <= 2 for a, b in zip((left, top, right, bottom), box)), f"{shape}: {s.box(R)}")
    check(s[box[0] - 1, 15] == B == s[20, box[1] - 1] == s[20, box[3] + 1], f"{shape}: what is round it")
r = new()
r.draw(collision.Box2f((8, 2)), Frame((20, 15), yaw=math.pi / 2), color=GREEN)
check(Seen(r.picture()).box(G) == (18, 7, 21, 22), "a box that is turned")
# angles are clockwise, as y is down
r = new()
r.draw(collision.Box2f((5, 1), center=(5, 0)), Frame((20, 15), yaw=0.5), color=RED)
s = Seen(r.picture())
check(s[26, 18] == R and s[26, 12] == B, "clockwise")
r = new()
r.draw(collision.Ball2f(radius=5), Frame((20, 15)))
check(Seen(r.picture())[20, 15] == W, "white if nothing is said")
r.draw(collision.Ball2f(radius=5), Frame((20, 15)), color=BLUE, opacity=0.5)
check(Seen(r.picture())[20, 15][0] in range(110, 145), "half transparent")
check(raises(TypeError, lambda: r.draw(collision.Ball3f(radius=5))), "a shape of space")
check(raises(TypeError, lambda: r.draw(collision.Ball2d(radius=5))), "one with double")
check(raises(TypeError, lambda: r.draw(None)), "nothing at all")
circle = [(math.cos(0.3 * i) * 9, math.sin(0.3 * i) * 9) for i in range(20)]
r = new()
check(r.draw(collision.Hull2f(circle[:16]), Frame((20, 15))) and not r.draw(collision.Hull2f(circle)), "16 points")
check(r.counts.left_out == 1, "with more it is left out")

r = new()
check(r.draw_line((5, 10.5), (15, 10.5), color=RED) is True, "a line")
s = Seen(r.picture())
check([s[10, y] for y in (9, 10, 11)] == [B, R, B], "it is one row")
r = new()
r.draw_line((5, 5), (5, 25), 4, color=GREEN)
check(Seen(r.picture()).box(G)[0::2] == (3, 6), f"a wide one: {Seen(r.picture()).box(G)}")

# --- texts -------------------------------------------------------------------------------

font = render2d.small_font
check((font.width, font.height) == (6, 8), f"the small font: {font}")
check(font.size_of("abc") == (18, 8) and font.size_of("a\nbcd", 2) == (36, 32), "the size of a text")
check(raises(ValueError, lambda: font.size_of("a", 0)) and raises(ValueError, lambda: font.size_of("a", 2**30)),
      "a size that makes no sense")
I = [".###.", "..#..", "..#..", "..#..", "..#..", "..#..", ".###."]


def text_as(rows, renderer):
    seen = Seen(renderer.picture())
    return ["".join("#" if c == R else "." for c in row) for row in seen.rows(4, 3, 5, 7)] == rows


r = new()
check(r.draw_text("I", (4, 3), color=RED) is True and text_as(I, r), "an I")
r = new()
r.draw_text("\nI", (4, -5), color=RED)
check(text_as(I, r), "in the second line")
r = new()
r.draw_text("I", (4, 3), color=RED, size=2)
check(Seen(r.picture()).box(R) == (6, 3, 11, 16), f"twice as large: {Seen(r.picture()).box(R)}")
r = new()
r.draw_text("I", (4, 3), color=RED, font=font)
check(text_as(I, r), "with that font")
own = render2d.Font(4, 3, bytes((0x00, 0x00, 0x00, 0xE0, 0xA0, 0xE0)), first="0")
r = new()
r.draw_text("101", (4, 3), color=RED, font=own)
s = Seen(r.picture())
check(s.rows(4, 3, 12, 3)[1] == [R, B, R, B, B, B, B, B, R, B, R, B], "a font of our own")
for wrong in ((0, 3, bytes(3)), (4, 0, bytes(3)), (4, 3, bytes(4)), (4, 3, b""), (65, 3, bytes(3))):
    check(raises(ValueError, lambda: render2d.Font(*wrong)), f"no font: {wrong}")
check(raises((TypeError, ValueError), lambda: render2d.Font(4, 3, bytes(3), first="ab")), "two first letters")
check(raises(ValueError, lambda: render2d.Font(4, 3, bytes(3), first="\u00e9")), "a first letter that is not ASCII")
check(raises((RuntimeError, TypeError), lambda: r.draw_text("a", (0, 0), font=render2d.Font.__new__(render2d.Font))),
      "a font without __init__")
for size in (0, -1, 2049):
    check(raises(ValueError, lambda: r.draw_text("a", (0, 0), size=size)), f"a text of size {size}")
# those with smooth edges, whose letters are not all as wide
for smooth, high in ((render2d.font16, 16), (render2d.font24, 24), (render2d.font32, 32), (render2d.digits48, 48)):
    check((smooth.width, smooth.height) == (0, high) and smooth.size_of("7\n7", 2)[1] == 4 * high, f"a font: {smooth}")
    check(smooth.size_of("1111") == smooth.size_of("7890"), f"digits are as wide as each other: {smooth}")
    check(smooth.size_of("\u00b0") != smooth.size_of("\u4e00") == smooth.size_of(" "), f"it has the sign for degrees: {smooth}")
    r = new()
    check(r.draw_text("1", (4, 0), color=GREEN, font=smooth), f"it can be drawn: {smooth}")
    seen = Seen(r.picture())
    colors = {color for row in seen.rows(0, 0, 40, 30) for color in row}
    check(G in colors and B in colors and len(colors) > 2, f"its edges are smooth: {smooth} {colors}")
check(render2d.font24.size_of("Wi")[0] > 2 * render2d.font24.size_of("i")[0], "a W is wider than an i")


class Clears:
    """A number that changes a text while it is read."""

    def __init__(self, text):
        self.text = text

    def __float__(self):
        self.text.clear()
        # (something else gets the memory where it was)
        self.others = [b"\n" * 100001 for _ in range(200)]
        return 4.0

    def __index__(self):
        return int(float(self))


changing = bytearray(b"I" * 100000)
check(font.size_of(changing, Clears(changing)) == (4 * 600000, 32), "a text that changes while its size is asked for")
changing = bytearray(b"I" + b" " * 100000)
r = new(max_letters=200000)
check(r.draw_text(changing, (Clears(changing), 3), color=RED) and text_as(I, r), "or while it is written")
check(r.draw_text("", (4, 3)) is False, "an empty text")

# what is half transparent, for all that there is to draw (images and shapes are above)
for what, draw in (
    ("a map", lambda r, **how: r.draw(render2d.TileMap(1, 1, b"\0", one(W, 8, 8), tile_width=8, tile_height=8), **how)),
    ("a line", lambda r, **how: r.draw_line((0, 4), (9, 4), 6, **how)),
    ("a text", lambda r, **how: r.draw_text("0", (0, 0), font=render2d.Font(8, 8, b"\xff" * 8, first="0"), **how)),
):
    seen = []
    for opacity in (1, 0.5, 0):
        r = new()
        check(draw(r, opacity=opacity) is (opacity > 0), f"{what}, opacity {opacity}")
        seen.append(Seen(r.picture())[4, 4])
    check(seen[0] == W and seen[1][0] in range(110, 145) and seen[1][2] == 255 and seen[2] == B, f"{what}: {seen}")

# --- the camera --------------------------------------------------------------------------

r = new()
r.begin(render2d.Camera((100, 50), (20, 15), zoom=2))
check(r.to_picture((100, 50)) == (20, 15) and r.to_picture((101, 52)) == (22, 19), "to the picture")
check(r.to_world((22, 19)) == (101, 52), "and back")
r.draw(one(R), Frame((100, 50)))
r.look()
r.draw(one(G, 2, 2), Frame((1, 1)))
s = Seen(r.picture())
check(s.box(R) == (16, 11, 23, 18) and s.box(G) == (0, 0, 1, 1), "zoomed, and then without a camera")
r.look(render2d.Camera((0, 0), (20, 15), angle=math.pi / 2))
x, y = r.to_picture((5, 0))
check(math.isclose(x, 20, abs_tol=1e-4) and math.isclose(y, 10, abs_tol=1e-4), f"turned clockwise: {x}, {y}")
camera = render2d.Camera((1, 2), (3, 4), zoom=0.5, angle=0.25)
check((camera.at, camera.on, camera.zoom, camera.angle) == ((1, 2), (3, 4), 0.5, 0.25), "what a camera is made of")
plain = render2d.Camera()
check((plain.at, plain.on, plain.zoom, plain.angle) == ((0, 0), (0, 0), 1, 0), "and what it is at first")
for wrong in ({"zoom": 0}, {"zoom": -1}, {"zoom": math.inf}, {"angle": math.nan}, {"at": (math.nan, 0)}):
    check(raises(ValueError, lambda: render2d.Camera(**wrong)), f"no camera: {wrong}")

# --- strips ------------------------------------------------------------------------------


def scene(renderer, x=20.0):
    renderer.begin()
    renderer.draw(tile_map, (3, 20))
    renderer.draw(collision.Ball2f(radius=5), Frame((x, 10)), color=GREEN)
    renderer.draw_text("Hi", (1, 1))
    return renderer


r = scene(new())
whole = r.picture()
strips = b"".join(r.render(i) for i in range(r.strips))
check(len(strips) == 2 * WIDTH * HEIGHT, "all strips together")
pixels = struct.unpack(f"<{WIDTH * HEIGHT}H", strips)
check(b"".join(bytes(((p >> 11) * 255 // 31, (p >> 5 & 63) * 255 // 63, (p & 31) * 255 // 31)) for p in pixels)
      == whole, "the picture is made of its strips")
check(all(scene(new(strip_height=h)).picture() == whole for h in (1, 7, 30, 1000)), "strips of any height")
check(raises(IndexError, lambda: r.render(4)), "a strip that there is not")

# --- what has changed --------------------------------------------------------------------


def changed(renderer):
    return [i for i in range(renderer.strips) if renderer.has_changed(i)]


r = scene(new())
check(changed(r) == [0, 1, 2, 3] and not r.has_changed(4), "at first all has changed")
r.render(1)
check(changed(r) == [0, 2, 3], "but for a strip that is rendered")
r.picture()
check(changed(r) == [], "after a picture nothing has")
check(changed(scene(r)) == [], "the same once more")
check(changed(scene(r, 21)) == [0, 1], f"where something moves: {changed(r)}")
r.picture()
r.forget()
check(changed(scene(r, 21)) == [0, 1, 2, 3], "and all of it when that is forgotten")

# An image that is gone, and another one that may be in its place: it looks different, so that has to
# be seen, whether it is at the same address or not.
r = new()
missed = 0
for i in range(200):
    r.begin()
    r.draw(one(R if i % 2 else G, 20, 20), Frame((15, 12)))
    gc.collect(0)
    missed += r.has_changed(1) is False
    check(Seen(r.picture())[15, 12] == (R if i % 2 else G), "the image of this picture")
check(missed == 0, f"an image in the place of another one: missed {missed} times")
missed = 0
for i in range(200): # (and with one strip after the other)
    r.begin()
    r.draw(one(R if i % 2 else G, 20, 20), Frame((15, 12)))
    missed += r.has_changed(1) is False
    for strip in range(r.strips):
        r.render(strip)
check(missed == 0, f"an image in the place of another one, by strips: missed {missed} times")


class Drawing:
    """Says what is below a strip, and draws in the same renderer when it is asked."""
    def __init__(self, renderer, color):
        self.renderer, self.color = renderer, color

    def __buffer__(self, flags):
        self.renderer.begin()
        self.renderer.draw(one(self.color, 20, 20), Frame((15, 12)))
        return memoryview(bytes(2 * WIDTH * 8))


if sys.version_info >= (3, 12): # (before that only what is written in C can say it)
    r = new(background=None)
    missed = 0
    for i in range(200):
        r.begin()
        r.draw(one(R, 20, 20), Frame((15, 12)))
        r.render(0)
        r.render(0, over=Drawing(r, G))
        r.begin()
        r.draw(one(B, 20, 20), Frame((15, 12)))
        missed += r.has_changed(0) is False
    check(missed == 0, f"what is drawn while a strip is asked for: missed {missed} times")
missed = 0
for i in range(200):
    r.begin()
    r.draw(render2d.TileMap(8, 8, bytes((i % 2,)) * 64, tiles, **two), (4, 4))
    missed += r.has_changed(1) is False
    r.picture()
check(missed == 0, f"a map in the place of another one: missed {missed} times")
missed = 0
for i in range(200):
    r.begin()
    r.draw_text("0", (4, 9), font=render2d.Font(8, 8, bytes((0xF0 if i % 2 else 0x0F,)) * 8, first="0"))
    missed += r.has_changed(1) is False
    r.picture()
check(missed == 0, f"a font in the place of another one: missed {missed} times")
# With images that are kept, only what they change counts, however many were gone before
kept = [one(R, 6, 6), one(G, 6, 6)]
for _ in range(2):
    r.begin()
    for i, image in enumerate(kept):
        r.draw(image, Frame((10, 4 + 16 * i)))
    now = changed(r)
    r.picture()
check(now == [], f"images that are kept: {now}")
r.begin()
r.draw(kept[0], Frame((10, 4)))
r.draw(kept[1].part(0, 0, 5, 6), Frame((10, 20)))
check(changed(r) == [2], f"a part of the same image: {changed(r)}")
# What is not drawn any more is let go when the next picture begins. The renderer can not know what is
# in its place then, so with the next new image all may have changed
r.begin()
r.draw(one(W), Frame((10, 4)))
r.picture()
r.begin()
r.draw(kept[0], Frame((10, 4)))
check(changed(r) == [0], f"nothing new: {changed(r)}")
r.picture()
r.begin()
r.draw(small, Frame((10, 4)))
check(changed(r) == [0, 1, 2, 3], f"a new image after one that is gone: {changed(r)}")

# --- what is kept alive ------------------------------------------------------------------

r = new()
for i in range(40):  # (nothing else keeps any of these)
    r.draw(one(R if i == 39 else G, 16, 16), Frame((20, 15)))
r.draw(render2d.TileMap(1, 1, b"\0", one(K, 2, 2), **two), (0, 0))
r.draw_text("0", (30, 2), color=RED, font=render2d.Font(8, 8, b"\xff" * 8, first="0"))
gc.collect()
others = [one(W, 16, 16) for _ in range(200)] + [render2d.Font(8, 8, bytes(8)) for _ in range(200)]
s = Seen(r.picture())
check((s[20, 15], s[0, 0], s[33, 5]) == (R, K, R), "all is kept until the picture is made")
del others
part = one(G, 8, 8).part(2, 2, 2, 2)
gc.collect()
r = new()
r.draw(part, Frame((5, 5)))
check(Seen(r.picture()).box(G) == (4, 4, 5, 5), "a part keeps its image")

# --- over something else -----------------------------------------------------------------

over = new(background=None)
check(over.picture() == bytes(3 * WIDTH * HEIGHT), "without a background it is black")
solid = render3d.Renderer(WIDTH, HEIGHT, strip_height=8, background=BLUE)
solid.begin(render3d.Camera((0, 0, 5), (0, 0, 0)))
solid.draw(render3d.make_box((1, 1, 1)), color=GREEN, lit=False)
over.draw(one(R), Frame((20, 15)))
s = Seen(over.picture(solid.picture()))
box = Seen(solid.picture()).box(G)
check(s[20, 15] == R and s[1, 1] == B and s.box(G) == box and box[2] - box[0] > 8, "over a picture of render3d")
strips = b"".join(over.render(i, solid.render(i)) for i in range(over.strips))
check(struct.unpack(f"<{WIDTH * HEIGHT}H", strips)[15 * WIDTH + 20] == RED, "and over its strips")
check(over.picture(solid.picture()) == b"".join(
    bytes(((p >> 11) * 255 // 31, (p >> 5 & 63) * 255 // 63, (p & 31) * 255 // 31))
    for p in struct.unpack(f"<{WIDTH * HEIGHT}H", strips)), "which are the same")
every = b"".join(bytes((r5 * 255 // 31, g6 * 255 // 63, r5 * 255 // 31)) for r5 in range(32) for g6 in range(64))
nothing = render2d.Renderer(64, 32, background=None)
check(nothing.picture(every) == every, "what is below stays as it is, in all colors")
check(nothing.render(0, bytes(range(256)) * 16) == bytes(range(256)) * 16, "also in a strip")
check(nothing.picture(bytearray(every)) == nothing.picture(memoryview(every)) == every, "from other kinds of bytes")
check(raises(ValueError, lambda: nothing.picture(every[:-1])) and raises(ValueError, lambda: nothing.render(0, b"12")),
      "what is below has another size")
check(raises(ValueError, lambda: new().picture(solid.picture())), "there is a background")

# --- how much there is room for ----------------------------------------------------------

r = render2d.Renderer(WIDTH, HEIGHT, max_things=2, max_corners=4, max_letters=3)
r.begin()
check(not r.draw_text("four", (0, 0)) and r.draw_text("two", (0, 0)), "too many letters")
check(r.draw(collision.Box2f((3, 3)), Frame((9, 9))) and not r.draw(one(R), Frame((9, 9))), "too many things")
c = r.counts
check((c.things, c.drawn, c.left_out) == (4, 2, 2), f"counts: {(c.things, c.drawn, c.left_out)}")
r.begin()
check(r.draw_line((1, 1), (9, 9)) and not r.draw(collision.Box2f((3, 3)), Frame((9.5, 9))), "too many corners")
check(c.things == 4 and r.counts.things == 2, "counts are of when they were asked for")
for wrong in ((0, 10), (10, 0), (2049, 10), (10, 2049), (-1, 10)):
    check(raises(ValueError, lambda: render2d.Renderer(*wrong)), f"no renderer: {wrong}")
check(raises(ValueError, lambda: render2d.Renderer(10, 10, strip_height=0)), "strips without a line")
for much in ("max_things", "max_corners", "max_letters"):
    check(raises(ValueError, lambda: render2d.Renderer(10, 10, **{much: 2**24 + 1})), f"too much of {much}")

# --- rings, outlines, polylines, gradients and clipping ------------------------------------

r = new()
ring = render2d.Arc(inner=5, outer=10, sweep=math.pi / 2)
check(r.draw(ring, Frame((20, 15)), color=RED), "a quarter of a ring")
seen = Seen(r.picture())
check((seen[26, 17], seen[20, 15], seen[13, 17], seen[26, 12]) == (R, B, B, B), "it is right below")
r = new()
check(r.draw(ring, Frame((20, 15), yaw=math.pi / 2), color=RED), "and turned")
seen = Seen(r.picture())
check((seen[17, 21], seen[26, 17]) == (R, B), "it is on the other side")
r = new()
r.draw(render2d.Arc(outer=10, sweep=-7, center=(20, 15)), color=RED)
seen = Seen(r.picture())
check(seen[20, 15] == R and seen.box(R) == (10, 5, 29, 24), "a disk")
arc = render2d.Arc(inner=1, outer=2, start=3, sweep=4, center=(5, 6))
check((arc.inner, arc.outer, arc.start, arc.sweep, arc.center) == (1, 2, 3, 4, (5, 6)), "an arc")
check(render2d.Arc().sweep > 6.28 and not r.draw(render2d.Arc(inner=2)), "all the way, and nothing")

r = new()
check(r.draw(collision.Box2f((8, 6)), Frame((20, 15)), color=RED, outline=2), "an outline")
seen = Seen(r.picture())
check((seen[12, 9], seen[13, 10], seen[14, 11], seen[27, 20]) == (R, R, B, R), "it is 2 wide")

r = new(max_things=1, max_corners=4)
corners = [(5.5, 5.5), (30.5, 5.5), (30.5, 20.5), (5.5, 5.5)]
check(r.draw_polyline(corners, color=RED), "a polyline is one thing")
seen = Seen(r.picture())
check((seen[5, 5], seen[17, 5], seen[30, 12], seen[17, 15]) == (R, R, R, B), "lines")
r = new()
check(r.draw_polyline([(0, 0), (10, 0)], 3, Frame((10.5, 5.5), yaw=math.pi / 2), color=RED), "turned")
check(Seen(r.picture())[10, 12] == R, "it goes down")
check(not r.draw_polyline([]), "no points")

r = new()
check(r.draw_gradient((2, 3, 10, 5), RED, GREEN), "a gradient")
seen = Seen(r.picture())
check((seen[2, 3], seen[11, 7], seen[2, 2], seen[12, 3], seen[2, 8]) == (R, G, B, B, B), "from top to bottom")
check(R != seen[5, 5] != G and seen[2, 5] == seen[11, 5], "and between them")

r = new()
check(r.clip_area == (0, 0, WIDTH, HEIGHT), "all of it")
r.clip((10, 5, 8, 100))
check(r.clip_area == (10, 5, 8, 25), "what is in the picture")
r.draw(collision.Box2f((50, 50)), color=RED)
r.clip()
r.draw(collision.Box2f((1, 1)), Frame((30, 20)), color=RED)
seen = Seen(r.picture())
check((seen[10, 5], seen[17, 29], seen[9, 5], seen[18, 5], seen[30, 20]) == (R, R, B, B, R), "clipped")
r.clip((1, 1, 1, 1))
r.begin()
check(r.clip_area == (0, 0, WIDTH, HEIGHT), "until the next picture")
check(raises(TypeError, lambda: r.clip((1, 2, 3))), "four numbers")

# --- texts about them --------------------------------------------------------------------

for thing, text in (
    (small, "<render2d.Image: 3 x 2>"),
    (tile_map, "<render2d.TileMap: 3 x 2 tiles of 2 x 2>"),
    (font, "<render2d.Font: 6 x 8>"),
    (camera, "render2d.Camera((1, 2), (3, 4), zoom=0.5, angle=0.25)"),
    (arc, "render2d.Arc(inner=1, outer=2, start=3, sweep=4, center=(5, 6))"),
):
    check(repr(thing).replace(".0", "") == text, f"{thing!r}")

print("render2d: " + (f"{failures} checks failed" if failures else "all checks passed"))
sys.exit(1 if failures else 0)
