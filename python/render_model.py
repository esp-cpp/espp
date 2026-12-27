"""Draw a 3D model (.glb, .gltf) into a PNG file with the code that runs on a microcontroller.

So the picture is what a small display shows, but for a pixel here and there. It is to see what is
left of a model at that size, how large its textures have to be, and what it takes.

    python render_model.py model.glb                       # writes model_picture.png
    python render_model.py model.glb turned.png --turn 40 --size 240x240 --texture 64
"""

import argparse
import math
import pathlib
import struct
import sys
import zlib

import espp


def write_png(path, width, height, rgb):
    """A PNG file of three bytes for each pixel."""

    def chunk(name, data):
        return struct.pack(">I", len(data)) + name + data + struct.pack(">I", zlib.crc32(name + data))

    rows = b"".join(b"\0" + rgb[3 * width * y : 3 * width * (y + 1)] for y in range(height))
    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    path.write_bytes(
        b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) + chunk(b"IDAT", zlib.compress(rows, 9)) + chunk(b"IEND", b"")
    )


def size_from(text):
    """The width and the height in a text like 320x240."""
    try:
        width, height = (int(number) for number in text.lower().split("x"))
    except ValueError:
        raise argparse.ArgumentTypeError(f"{text!r} is not like 320x240") from None
    if not (1 <= width <= 2048 and 1 <= height <= 2048):
        raise argparse.ArgumentTypeError("each way it is 1 to 2048 pixels")
    return width, height


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("model", type=pathlib.Path)
    parser.add_argument("picture", type=pathlib.Path, nargs="?",
                        help="where to (default: beside the model, as NAME_picture.png)")
    parser.add_argument("--size", type=size_from, default="320x240", help="of the display (default: %(default)s)")
    parser.add_argument("--texture", type=int, default=128,
                        help="most pixels of a texture each way, a power of two (default: %(default)s)")
    parser.add_argument("--turn", type=float, default=30, help="how far to go round it, degrees (default: %(default)s)")
    parser.add_argument("--above", type=float, default=20, help="and how high to look from, degrees (default: %(default)s)")
    args = parser.parse_args()
    width, height = args.size
    try:
        model = espp.gltf.load_file(args.model, largest_texture=args.texture, to_middle=True)
    except (OSError, ValueError, MemoryError) as error:
        sys.exit(f"{error}")
    # (a model's texture often has the same name as the model)
    picture = args.picture or args.model.with_name(args.model.stem + "_picture.png")
    counts = model.counts
    print(f"{len(model.parts)} parts, {counts.vertices} vertices, {counts.triangles} triangles, "
          f"{counts.textures} textures: {counts.bytes / 1024:.0f} KB of memory, on a microcontroller a little less")
    if counts.left_out or counts.pictures_left_out:
        print(f"left out: {counts.left_out} parts and {counts.pictures_left_out} pictures that cannot be read")

    size = math.hypot(*model.half)
    if size == 0:
        sys.exit("all of it is in one place, so there is nothing to see")
    turn, above = math.radians(args.turn), math.radians(args.above)
    view = 0.9  # from the top of the picture to its bottom, rad
    away = size / math.sin(min(view, view * width / height) / 2)
    eye = (away * math.cos(above) * math.sin(turn), away * math.sin(above), away * math.cos(above) * math.cos(turn))
    camera = espp.render3d.Camera(eye, (0, 0, 0), field_of_view=view, nearest=max(away - size, away / 50),
                                  furthest=away + size)
    renderer = espp.render3d.Renderer(width, height, max_vertices=65536, max_triangles=1000000,
                                      max_meshes=min(len(model.parts), 65536),
                                      background=espp.render3d.rgb565(32, 36, 48))
    renderer.begin(camera, light=(0.4, 0.8, 0.6), ambient=0.4)
    renderer.draw(model)
    drawn = renderer.counts
    if drawn.left_out:
        print(f"not in the picture: {drawn.left_out} triangles and parts that there was no room for")
    write_png(picture, width, height, renderer.picture())
    print(f"wrote {picture}; seen like this it takes a renderer with room for {drawn.vertices} vertices "
          f"and {drawn.triangles_drawn} triangles")


if __name__ == "__main__":
    main()
