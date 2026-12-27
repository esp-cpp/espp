"""Draw a 3D model (.glb, .gltf) as a microcontroller would, into a PNG file.

It is the same code that runs on a board, so the picture is what its display shows: to see what
is left of a model at that size, how large its textures have to be, and how much memory it takes.

    python render_model.py model.glb                       # writes model.png
    python render_model.py model.glb turned.png --turn 40 --size 240x240 --texture 64
"""

import argparse
import math
import pathlib
import struct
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


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("model", type=pathlib.Path)
    parser.add_argument("picture", type=pathlib.Path, nargs="?", help="where to (default: beside the model)")
    parser.add_argument("--size", default="320x240", help="of the display (default: %(default)s)")
    parser.add_argument("--texture", type=int, default=128, help="most pixels of a texture each way (default: %(default)s)")
    parser.add_argument("--turn", type=float, default=30, help="how far to go round it, degrees (default: %(default)s)")
    parser.add_argument("--above", type=float, default=20, help="and how high to look from, degrees (default: %(default)s)")
    args = parser.parse_args()
    width, height = map(int, args.size.split("x"))

    model = espp.gltf.load_file(args.model, largest_texture=args.texture, to_middle=True)
    counts = model.counts
    print(f"{len(model.parts)} parts, {counts.vertices} vertices, {counts.triangles} triangles, "
          f"{counts.textures} textures; about {counts.bytes / 1024:.0f} KB of memory")
    if counts.left_out or counts.pictures_left_out:
        print(f"left out: {counts.left_out} parts and {counts.pictures_left_out} pictures that cannot be read")

    size = math.hypot(*model.half)
    turn, above = math.radians(args.turn), math.radians(args.above)
    view = 0.9  # from the top of the picture to its bottom, rad
    away = size / math.sin(min(view, view * width / height) / 2)
    eye = (away * math.cos(above) * math.sin(turn), away * math.sin(above), away * math.cos(above) * math.cos(turn))
    camera = espp.render3d.Camera(eye, (0, 0, 0), field_of_view=view, nearest=max(away - size, away / 50),
                                  furthest=away + size)
    renderer = espp.render3d.Renderer(width, height, max_vertices=65536, max_triangles=200000,
                                      max_meshes=max(len(model.parts), 1), background=espp.render3d.rgb565(32, 36, 48))
    renderer.begin(camera, light=(0.4, 0.8, 0.6), ambient=0.4)
    renderer.draw(model)
    picture = args.picture or args.model.with_suffix(".png")
    write_png(picture, width, height, renderer.picture())
    drawn = renderer.counts
    if drawn.left_out:
        print(f"not in the picture: {drawn.left_out} triangles and parts that there was no room for")
    print(f"{drawn.triangles_drawn} triangles face the camera; wrote {picture}")


if __name__ == "__main__":
    main()
