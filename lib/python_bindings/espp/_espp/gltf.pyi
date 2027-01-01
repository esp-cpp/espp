"""
Reads 3D models from glTF 2.0 files.
"""
from __future__ import annotations
import collections.abc
import espp._espp.render3d
import os
import typing
import typing_extensions
__all__: list[str] = ['Counts', 'Model', 'Part', 'load', 'load_file']
class Part:
    """
    A piece of a model that looks the same all over.
    """
    def __repr__(self) -> str:
        ...
    @property
    def blend(self) -> espp._espp.render3d.Blend:
        """
        Whether it can be seen through: then it is Blend.Mix
        """
    @property
    def color(self) -> int:
        """
        The color of it all, as rgb565() makes it, without a texture
        """
    @property
    def lit(self) -> bool:
        """
        Whether the light counts
        """
    @property
    def name(self) -> str:
        """
        Of the node it is from, or of its mesh
        """
    @property
    def opacity(self) -> float:
        """
        How much of its color there is then, 0 to 1. Each color of its texture may have less
        """
    @property
    def textured(self) -> bool:
        """
        Whether it has a texture
        """
    @property
    def triangles(self) -> int:
        """
        How many triangles it has
        """
    @property
    def two_sided(self) -> bool:
        """
        Whether it is seen from behind as well
        """
    @property
    def vertices(self) -> int:
        """
        And vertices
        """
class Counts:
    """
    What there was in a file.
    """
    @property
    def bytes(self) -> int:
        """
        How much memory it takes on this computer
        """
    @property
    def left_out(self) -> int:
        """
        Pieces that cannot be drawn
        """
    @property
    def pictures_left_out(self) -> int:
        """
        Pictures that could not be read
        """
    @property
    def textures(self) -> int:
        ...
    @property
    def triangles(self) -> int:
        ...
    @property
    def vertices(self) -> int:
        ...
class Model:
    """
    A model from a glTF 2.0 file, ready to be drawn by a render3d.Renderer. load() and load_file() make one.
    """
    def __repr__(self) -> str:
        ...
    @property
    def center(self) -> tuple[float, float, float]:
        """
        The middle of the smallest box round it all
        """
    @property
    def counts(self) -> Counts:
        """
        What there was in the file
        """
    @property
    def half(self) -> tuple[float, float, float]:
        """
        Half the size of that box
        """
    @property
    def parts(self) -> list[Part]:
        """
        The pieces of it
        """
def load(data: typing_extensions.Buffer, *, largest_texture: typing.SupportsInt | typing.SupportsIndex = 128, texture_bits: typing.SupportsInt | typing.SupportsIndex = 16, scale: typing.SupportsFloat | typing.SupportsIndex = 1.0, to_middle: bool = False, most_bytes: typing.SupportsInt | typing.SupportsIndex | None = None, largest_picture: typing.SupportsInt | typing.SupportsIndex = 4096, decode_picture: collections.abc.Callable[[bytes], tuple[typing.SupportsInt | typing.SupportsIndex, typing.SupportsInt | typing.SupportsIndex, typing_extensions.Buffer] | None] | None = None) -> Model:
    """
    Read the bytes of a file, with all that it needs in it. largest_texture: how many pixels a texture has at the most each way: a power of two up to 256, or the next one below. texture_bits: how many each of them may take: 16, or 8 or 4 with a palette for each texture, of the 256 or 16 colors that do best for it. scale: how much larger it is than in the file; below 0 mirrors it. to_middle: whether to put its middle at its origin. most_bytes: how much memory it may take. largest_picture: how many pixels a picture in the file may have each way. decode_picture: for pictures that are not PNG: it is given the bytes of one, and returns its width, its height and four bytes for each pixel, or None. Raises ValueError for what cannot be read, and MemoryError for what is too large.
    """
def load_file(path: os.PathLike | str | bytes, *, largest_texture: typing.SupportsInt | typing.SupportsIndex = 128, texture_bits: typing.SupportsInt | typing.SupportsIndex = 16, scale: typing.SupportsFloat | typing.SupportsIndex = 1.0, to_middle: bool = False, most_bytes: typing.SupportsInt | typing.SupportsIndex | None = None, largest_picture: typing.SupportsInt | typing.SupportsIndex = 4096, decode_picture: collections.abc.Callable[[bytes], tuple[typing.SupportsInt | typing.SupportsIndex, typing.SupportsInt | typing.SupportsIndex, typing_extensions.Buffer] | None] | None = None) -> Model:
    """
    Read a .glb or .gltf file, and what it refers to beside it. largest_texture: how many pixels a texture has at the most each way: a power of two up to 256, or the next one below. texture_bits: how many each of them may take: 16, or 8 or 4 with a palette for each texture, of the 256 or 16 colors that do best for it. scale: how much larger it is than in the file; below 0 mirrors it. to_middle: whether to put its middle at its origin. most_bytes: how much memory it may take. largest_picture: how many pixels a picture in the file may have each way. decode_picture: for pictures that are not PNG: it is given the bytes of one, and returns its width, its height and four bytes for each pixel, or None. Raises ValueError for what cannot be read, and MemoryError for what is too large. A file that cannot be read raises what open() does.
    """
