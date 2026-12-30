"""Draw a camp in the woods into PNG files, by day and by night, as a small display shows it.

It is to show what `espp.render3d` can do beyond meshes: trees, smoke and sparks that are pictures
which face the camera, shadows on the ground, fog, and light with a color. A microcontroller draws
the same, with the same code. All pictures are made here, so there is nothing to load.

    python render3d_camp.py                 # writes camp.png and camp_night.png
    python render3d_camp.py --size 480x320 --folder pictures
"""

import argparse
import math
import pathlib
import random

from espp import collision, render3d
from render_model import size_from, write_png

UP = (0, 1, 0)
FIRE = (1.2, 0, 0.6)  # where it is


def rgb(red, green, blue):
    """A color, 0 to 255 each."""
    return render3d.rgb565(*(max(0, min(255, round(v))) for v in (red, green, blue)))


def texture_of(width, height, color_at):
    """A texture of what color_at(x, y) says: red, green and blue, or None for a hole."""
    pixels = bytearray()
    for y in range(height):
        for x in range(width):
            color = color_at(x, y)
            pixels += bytes((*color, 255) if color else (0, 0, 0, 0))
    return render3d.Texture(width, height, bytes(pixels), holes=True)


def grass(x, y):
    shade = (0 if (x < 8) == (y < 8) else 18) + (x * 7 + y * 5) % 6
    return 88 + shade, 120 + shade, 68 + shade


def boards(x, y):
    rim = min(x, y) < 2 or max(x, y) > 13
    shade = (200 if rim else 90 if y % 4 == 1 else 165) + (x * 7 + y * 13) % 5 * 5
    return shade, shade * 3 // 4, shade * 2 // 5


def fir(x, y):
    """A tree of 32 x 64 pixels: three rows of branches on a trunk."""
    half = y % 18 / 2 + y / 9 + 2 if y < 52 else 2
    if abs(x - 15.5) > half:
        return None
    return (30 + (x * 7 + y * 5) % 20, 95 + (x * 11 + y * 3) % 40, 45) if y < 52 else (100, 70, 45)


def soft_disc(palette):
    """Something round and soft of 16 colors, from nothing at its rim to all of it in the middle."""

    def much(x, y):
        left = max(0.0, 1 - ((x - 15.5) ** 2 + (y - 15.5) ** 2) / 15.5**2)
        return round(15 * left * left)

    numbers = [much(x, y) for y in range(32) for x in range(32)]
    halves = bytes(a << 4 | b for a, b in zip(numbers[::2], numbers[1::2]))
    return render3d.Texture(32, 32, halves, palette=palette, bits=4)


def turned(place, angle):
    """Where a thing is, turned about the way up, rad."""
    return collision.Frame3f(place, rotation=(math.cos(angle / 2), 0, math.sin(angle / 2), 0))


def draw_camp(renderer, night):
    """Put it all into a picture."""
    any_of = random.Random(5)  # (the same in both pictures)
    ground = texture_of(16, 16, grass)
    wood = texture_of(16, 16, boards)
    tree = texture_of(32, 64, fir)
    smoke = soft_disc(b"".join(bytes((255, 255, 255, i * 17)) for i in range(16)))  # more or less opaque
    glow = soft_disc(b"".join(bytes((i * 17, i * 17, i * 17, 255)) for i in range(16)))  # or bright

    camera = render3d.Camera((0, 1.7, 5), (0, 0.9, 0))
    if night:
        renderer.begin(
            camera,
            light=(0.6, 0.8, 0.35),
            ambient=0.3,
            light_color=rgb(40, 50, 90),
            ambient_color=rgb(90, 110, 200),
            lamps=[render3d.Lamp((FIRE[0], 0.7, FIRE[2]), reach=6, color=rgb(255, 150, 50), brightness=2)],
            fog=render3d.Fog(4, 26, color=rgb(10, 14, 30)),
        )
    else:
        renderer.begin(camera, light=(0.6, 0.8, 0.35), fog=render3d.Fog(4, 26, color=rgb(190, 205, 220)))

    def put(mesh, frame, **look):
        renderer.draw(mesh, frame, **look)
        if not night:  # (a fire throws none here)
            renderer.draw_shadow(mesh, frame, opacity=0.45)

    renderer.draw(render3d.make_floor(40, 40, repeat=40, pieces=40), texture=ground, lit=night)
    crate, ball = render3d.make_box((0.5, 0.5, 0.5)), render3d.make_ball(0.4)
    log = render3d.make_capsule((-0.5, 0, 0), (0.5, 0, 0), 0.13)
    put(crate, turned((-1.3, 0.5, 0), 0.5), texture=wood)
    put(crate, turned((-1.2, 1.5, 0), 0.9), texture=wood)
    put(ball, collision.Frame3f((0.2, 0.4, 1.3)), color=rgb(230, 80, 60))
    put(log, turned((0.75, 0.13, 0.9), 1.1), color=rgb(130, 90, 60))
    put(log, turned((1.7, 0.13, 0.75), -1.0), color=rgb(130, 90, 60))
    for i in range(6):
        put(crate, turned((3 - 0.4 * i, 0.5, -3 * i - 2), 0.3 * i), texture=wood)

    # trees, half of them the other way round
    trees = []
    for i in range(60):
        height = any_of.uniform(2.2, 3.6)
        trees.append(
            render3d.Sprite(
                (any_of.uniform(-14, 14), height / 2, any_of.uniform(-24, -2.5)),
                width=height / 2,
                height=height,
                along=UP,
                part=(1, 0, -1, 1) if i % 2 else (0, 0, 1, 1),
            )
        )
    renderer.draw_sprites(trees, texture=tree, lit=night)

    # smoke, which gets larger, lighter and thinner on its way up
    puffs = []
    for i in range(14):
        share, shade = i / 14, 90 + 110 * i / 14
        size = 0.5 + 0.9 * share
        at = (FIRE[0] + 0.5 * share + any_of.uniform(-0.1, 0.1), 0.5 + 2.4 * share, FIRE[2] - 0.1)
        puffs.append(
            render3d.Sprite(
                at,
                width=size,
                height=size,
                turn=any_of.uniform(0, 6),
                color=rgb(shade, shade, shade),
                opacity=0.8 * (1 - share),
            )
        )
    renderer.draw_sprites(puffs, texture=smoke, blend=render3d.Blend.Mix)

    # flames, and sparks that are drawn out along the way they fly
    flames = [
        render3d.Sprite(
            (FIRE[0] + any_of.uniform(-0.12, 0.12), 0.15 + 0.08 * i, FIRE[2]),
            width=0.7 - 0.07 * i,
            height=0.8 - 0.07 * i,
            color=rgb(255, 170 - 14 * i, 60 - 8 * i),
            opacity=0.8,
        )
        for i in range(7)
    ]
    renderer.draw_sprites(flames, texture=glow, lit=False, blend=render3d.Blend.Add)
    sparks = []
    for _ in range(40):
        way = (any_of.uniform(-1, 1), any_of.uniform(0.3, 2), any_of.uniform(-1, 1))
        far = any_of.uniform(0.2, 1)
        at = tuple(start + far * step for start, step in zip((FIRE[0], 0.4, FIRE[2]), way))
        color = rgb(255, any_of.uniform(120, 230), 60)
        sparks.append(render3d.Sprite(at, width=0.03, height=0.16, along=way, color=color))
    renderer.draw_sprites(sparks, lit=False, blend=render3d.Blend.Add)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--size", type=size_from, default="320x240", help="of the display (default: %(default)s)")
    parser.add_argument("--folder", type=pathlib.Path, default=pathlib.Path("."), help="where to (default: here)")
    args = parser.parse_args()
    width, height = args.size
    renderer = render3d.Renderer(width, height, max_vertices=4000, max_triangles=2000, max_meshes=64)
    for name, night in (("camp.png", False), ("camp_night.png", True)):
        draw_camp(renderer, night)
        write_png(args.folder / name, width, height, renderer.picture())
        counts = renderer.counts
        print(f"{args.folder / name}: {counts.triangles_drawn} triangles and {counts.vertices} vertices in view"
              + (f", NO ROOM for {counts.left_out} more" if counts.left_out else ""))


if __name__ == "__main__":
    main()
