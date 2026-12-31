"""
A small 3D renderer that needs no frame buffer.
"""
from __future__ import annotations
import collections.abc
import espp._espp.collision
import espp._espp.gltf
import typing
import typing_extensions
__all__: list[str] = ['Blend', 'Camera', 'Counts', 'Fog', 'Lamp', 'Mesh', 'Renderer', 'Sprite', 'Texture', 'make_ball', 'make_box', 'make_capsule', 'make_floor', 'make_shape', 'rgb565']
class Blend:
    """
    How a thing goes over what is behind it.
    
    Members:
    
      Cover : It hides it
    
      Mix : It lets some of it be seen, by its opacity: for glass, water or smoke. With a palette each color can be more or less opaque as well
    
      Add : Its color is added to it, so that it gets brighter: for fire, a beam or a glow
    """
    Add: typing.ClassVar[Blend]
    Cover: typing.ClassVar[Blend]
    Mix: typing.ClassVar[Blend]
    __members__: typing.ClassVar[dict[str, Blend]]
    @typing.overload
    def __eq__(self, other: Blend) -> bool:
        ...
    @typing.overload
    def __eq__(self, other: typing.Any) -> bool:
        ...
    def __getstate__(self) -> int:
        ...
    def __hash__(self) -> int:
        ...
    def __index__(self) -> int:
        ...
    def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __int__(self) -> int:
        ...
    @typing.overload
    def __ne__(self, other: Blend) -> bool:
        ...
    @typing.overload
    def __ne__(self, other: typing.Any) -> bool:
        ...
    def __repr__(self) -> str:
        ...
    def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __str__(self) -> str:
        ...
    @property
    def name(self) -> str:
        ...
    @property
    def value(self) -> int:
        ...
class Lamp:
    """
    A light at a place, such as a lamp or a fire: all round it, and less the further away something is.
    """
    def __init__(self, position: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], *, reach: typing.SupportsFloat | typing.SupportsIndex = 3.0, color: typing.SupportsInt | typing.SupportsIndex = 65535, brightness: typing.SupportsFloat | typing.SupportsIndex = 1.0) -> None:
        """
        reach: from there on there is nothing of it. color: as rgb565() makes it. brightness: next to it, 1 as the light, or more. What is near one has to be of triangles that are not much larger than it reaches, as it is worked out at their corners.
        """
    def __repr__(self) -> str:
        ...
    @property
    def brightness(self) -> float:
        ...
    @property
    def color(self) -> int:
        ...
    @property
    def position(self) -> tuple[float, float, float]:
        ...
    @property
    def reach(self) -> float:
        ...
class Fog:
    """
    Fog, or haze, dust or deep water: the further away something is, the more it has its color.
    """
    def __init__(self, start: typing.SupportsFloat | typing.SupportsIndex = 5.0, end: typing.SupportsFloat | typing.SupportsIndex = 30.0, *, color: typing.SupportsInt | typing.SupportsIndex = 48730, background: bool = True) -> None:
        """
        start: how far ahead it begins. end: from there on there is nothing else to be seen. color: as rgb565() makes it. background: whether it is all that there is to be seen where nothing was drawn.
        """
    def __repr__(self) -> str:
        ...
    @property
    def background(self) -> bool:
        ...
    @property
    def color(self) -> int:
        ...
    @property
    def end(self) -> float:
        ...
    @property
    def start(self) -> float:
        ...
class Sprite:
    """
    A picture that always faces the camera, such as a spark, a puff of smoke or a tree.
    """
    def __init__(self, position: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], *, width: typing.SupportsFloat | typing.SupportsIndex = 1.0, height: typing.SupportsFloat | typing.SupportsIndex = 1.0, turn: typing.SupportsFloat | typing.SupportsIndex = 0.0, along: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0, 0.0), color: typing.SupportsInt | typing.SupportsIndex = 65535, opacity: typing.SupportsFloat | typing.SupportsIndex = 1.0, part: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0, 1.0, 1.0)) -> None:
        """
        position: its middle. turn: in the picture, counter-clockwise, rad. along: which way its top is, and then it only turns round that to face the camera: up for a tree, or the way that a spark flies. color: with a texture its colors are times this one. opacity: where it is drawn with a blend. part: of the texture, as (left, top, width, height), 0 to 1 each. With a width or a height of less than 0 it is the other way round.
        """
    def __repr__(self) -> str:
        ...
    @property
    def along(self) -> tuple[float, float, float]:
        ...
    @property
    def color(self) -> int:
        ...
    @property
    def height(self) -> float:
        ...
    @property
    def opacity(self) -> float:
        ...
    @property
    def part(self) -> tuple[float, float, float, float]:
        ...
    @property
    def position(self) -> tuple[float, float, float]:
        ...
    @property
    def turn(self) -> float:
        ...
    @property
    def width(self) -> float:
        ...
class Texture:
    """
    A picture to put on a mesh: a power of two pixels each way, up to 256, and it repeats.
    """
    def __init__(self, width: typing.SupportsInt | typing.SupportsIndex, height: typing.SupportsInt | typing.SupportsIndex, pixels: typing_extensions.Buffer, *, holes: bool = False, palette: typing_extensions.Buffer | None = None, bits: typing.SupportsInt | typing.SupportsIndex = 8) -> None:
        """
        pixels: red, green, blue and how opaque, a byte each, row by row, as png.decode() gives them. holes: leave out those that are less than half opaque. palette: up to 256 colors, four such bytes for each, of which those are always left out, but with Blend.Mix and Blend.Add each can be more or less opaque; those that there are not are black. Then pixels are the numbers of them, a byte each, or with bits=4 and up to 16 colors two in a byte, the left one in its upper half, and without a gap between the rows.
        """
    def __repr__(self) -> str:
        ...
    def with_palette(self, palette: typing_extensions.Buffer) -> Texture:
        """
        The same texture with other colors. It takes no pixels of its own.
        """
    @property
    def height(self) -> int:
        ...
    @property
    def width(self) -> int:
        ...
class Mesh:
    """
    The surface of a thing: triangles, counter-clockwise when seen from outside.
    """
    def __init__(self, vertices: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]], triangles: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex], *, normals: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]] | None = None, places: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]] | None = None, colors: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex] | None = None) -> None:
        """
        vertices: up to 16777216 points, and 65536 if it is to be drawn on a microcontroller as well. triangles: the numbers of three of them for each. For each vertex there can be its normal, a unit vector, its place on a texture, 0 to 1 each way, and its color, as rgb565() makes it. Without normals the light does not reach it, so draw it with lit=False.
        """
    def __repr__(self) -> str:
        ...
    @property
    def center(self) -> tuple[float, float, float]:
        """
        The middle of a sphere round it
        """
    @property
    def colors(self) -> list[int] | None:
        """
        The color of each vertex (a copy), or None
        """
    @property
    def normals(self) -> list[tuple[float, float, float]]:
        """
        The normal of each vertex (a copy)
        """
    @property
    def places(self) -> list[tuple[float, float]]:
        """
        The place of each vertex on a texture (a copy)
        """
    @property
    def radius(self) -> float:
        """
        And how large that is
        """
    @property
    def triangles(self) -> list[int]:
        """
        Three vertices for each (a copy)
        """
    @property
    def vertices(self) -> list[tuple[float, float, float]]:
        """
        Where its vertices are (a copy)
        """
class Camera:
    """
    Where the scene is seen from.
    """
    def __init__(self, eye: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], at: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], *, up: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 1.0, 0.0), field_of_view: typing.SupportsFloat | typing.SupportsIndex = 1.0, nearest: typing.SupportsFloat | typing.SupportsIndex = 0.10000000149011612, furthest: typing.SupportsFloat | typing.SupportsIndex = 1000.0) -> None:
        """
        eye: where it is. at: what is in the middle of the picture. field_of_view: from its top to its bottom, rad. nearest, furthest: nothing nearer or further away is drawn. The furthest is up to 16384 times as far as the nearest.
        """
    @property
    def field_of_view(self) -> float:
        ...
    @property
    def frame(self) -> espp._espp.collision.Frame3f:
        """
        x is to the right in the picture, y down
        """
    @property
    def furthest(self) -> float:
        ...
    @property
    def nearest(self) -> float:
        ...
class Counts:
    """
    What there was to do for a picture.
    """
    @property
    def left_out(self) -> int:
        """
        What there was no room for
        """
    @property
    def meshes(self) -> int:
        """
        The calls of draw()
        """
    @property
    def meshes_drawn(self) -> int:
        """
        Those that are at least partly in view
        """
    @property
    def triangles(self) -> int:
        """
        How many triangles those have
        """
    @property
    def triangles_drawn(self) -> int:
        """
        Those that face the camera
        """
    @property
    def vertices(self) -> int:
        """
        How many vertices they took
        """
class Renderer:
    """
    Draws meshes with the code that runs on a microcontroller: begin() a picture, draw() what is in it, and get the picture() or one strip after another. What there is no room for is left out: see counts.
    """
    def __init__(self, width: typing.SupportsInt | typing.SupportsIndex = 320, height: typing.SupportsInt | typing.SupportsIndex = 240, *, strip_height: typing.SupportsInt | typing.SupportsIndex = 40, max_vertices: typing.SupportsInt | typing.SupportsIndex = 2048, max_triangles: typing.SupportsInt | typing.SupportsIndex = 2048, max_meshes: typing.SupportsInt | typing.SupportsIndex = 128, background: typing.SupportsInt | typing.SupportsIndex | None = 0, swap_bytes: bool = False) -> None:
        """
        background: the color where there is nothing, or None, which is black here. swap_bytes: whether render() gives the high byte of a pixel first, as most displays want it.
        """
    def begin(self, camera: Camera, *, light: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.4000000059604645, 0.800000011920929, 0.44999998807907104), ambient: typing.SupportsFloat | typing.SupportsIndex = 0.3499999940395355, light_color: typing.SupportsInt | typing.SupportsIndex = 65535, ambient_color: typing.SupportsInt | typing.SupportsIndex = 65535, lamps: collections.abc.Sequence[Lamp] = [], fog: Fog | None = None) -> None:
        """
        Begin a new picture. light: toward the light. ambient: how bright what it does not reach is, 0 to 1. light_color, ambient_color: of both, as rgb565() makes them. lamps: any number of Lamp, of which the first eight that reach a mesh count for it. fog: a Fog, or None.
        """
    @typing.overload
    def draw(self, mesh: Mesh, frame: espp._espp.collision.Frame3f | None = None, *, texture: Texture | None = None, color: typing.SupportsInt | typing.SupportsIndex = 65535, lit: bool = True, two_sided: bool = False, blend: Blend = Blend.Cover, opacity: typing.SupportsFloat | typing.SupportsIndex = 1.0) -> bool:
        """
        Put a thing into the picture. color: of all of it, if it has no texture and no colors of its own. blend: whether it can be seen through, and opacity how much of its color there is then, 0 to 1. Such things are drawn after all others, the furthest first. Returns whether any of it is to be seen.
        """
    @typing.overload
    def draw(self, model: espp._espp.gltf.Model, frame: espp._espp.collision.Frame3f | None = None) -> bool:
        """
        Put a model into the picture.
        """
    @typing.overload
    def draw_shadow(self, mesh: Mesh, frame: espp._espp.collision.Frame3f | None = None, *, on: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0, 0.0), normal: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 1.0, 0.0), opacity: typing.SupportsFloat | typing.SupportsIndex = 0.5, color: typing.SupportsInt | typing.SupportsIndex = 0, two_sided: bool = False) -> bool:
        """
        Put the shadow of a thing on something flat, away from the light. on: a place on that. normal: which way it faces. opacity: how dark the shadow is, 0 to 1. two_sided: for a thing that has only one side. Returns whether any of it is to be seen.
        """
    @typing.overload
    def draw_shadow(self, model: espp._espp.gltf.Model, frame: espp._espp.collision.Frame3f | None = None, *, on: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0, 0.0), normal: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 1.0, 0.0), opacity: typing.SupportsFloat | typing.SupportsIndex = 0.5, color: typing.SupportsInt | typing.SupportsIndex = 0) -> bool:
        """
        Put the shadow of a model on something flat.
        """
    def draw_sprites(self, sprites: collections.abc.Sequence[Sprite], *, texture: Texture | None = None, lit: bool = True, blend: Blend = Blend.Cover, opacity: typing.SupportsFloat | typing.SupportsIndex = 1.0) -> bool:
        """
        Put pictures that face the camera into it, any number of Sprite, with the same texture. lit: all light counts, wherever it comes from. With Blend.Mix they go over each other the furthest first, and over others by how far away they are on average. Returns whether any of them is to be seen.
        """
    def first_line(self, strip: typing.SupportsInt | typing.SupportsIndex) -> int:
        """
        The first line of a strip
        """
    def forget(self) -> None:
        """
        Take all strips as changed until they are rendered again.
        """
    def has_changed(self, strip: typing.SupportsInt | typing.SupportsIndex) -> bool:
        """
        Whether anything in a strip is not as it was when that was rendered the last time, by render() or by picture(). Keep the meshes, textures and models that you draw again: once one that was drawn is gone, all strips count as changed when the next new one is drawn.
        """
    def lines(self, strip: typing.SupportsInt | typing.SupportsIndex) -> int:
        """
        How many lines a strip has
        """
    def picture(self, *, threads: typing.SupportsInt | typing.SupportsIndex = 0) -> bytes:
        """
        All of the picture: red, green and blue for each pixel, a byte each. threads: how many make it, or 0 for as many as it is worth. Other threads of python go on meanwhile.
        """
    def render(self, strip: typing.SupportsInt | typing.SupportsIndex) -> bytes:
        """
        One strip of the picture: two bytes for each pixel, as rgb565() has it. Other threads of python go on meanwhile, and can each make another strip.
        """
    @property
    def counts(self) -> Counts:
        """
        What there was to do since begin()
        """
    @property
    def height(self) -> int:
        ...
    @property
    def strips(self) -> int:
        ...
    @property
    def width(self) -> int:
        ...
def make_ball(radius: typing.SupportsFloat | typing.SupportsIndex, *, center: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0, 0.0), around: typing.SupportsInt | typing.SupportsIndex = 16) -> Mesh:
    """
    A ball. around: how many corners it has round its middle, 3 to 64.
    """
def make_box(half: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], *, center: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0, 0.0), repeat: typing.SupportsFloat | typing.SupportsIndex = 1.0) -> Mesh:
    """
    A box. half: half its size along each axis. repeat: how often a texture is on each side.
    """
def make_capsule(start: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], end: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], radius: typing.SupportsFloat | typing.SupportsIndex, *, around: typing.SupportsInt | typing.SupportsIndex = 12) -> Mesh:
    """
    A bar with round ends. around: how many corners it has round it, 3 to 64.
    """
def make_floor(half_x: typing.SupportsFloat | typing.SupportsIndex, half_z: typing.SupportsFloat | typing.SupportsIndex, *, repeat: typing.SupportsFloat | typing.SupportsIndex = 1.0, pieces: typing.SupportsInt | typing.SupportsIndex = 1) -> Mesh:
    """
    A flat floor, seen from above. pieces: how many squares it is made of to a side, 1 to 64.
    """
def make_shape(shape: espp._espp.collision.Box3f | espp._espp.collision.Ball3f | espp._espp.collision.Capsule3f) -> Mesh:
    """
    What a shape of espp.collision looks like: a box, a ball or a capsule.
    """
def rgb565(red: typing.SupportsInt | typing.SupportsIndex, green: typing.SupportsInt | typing.SupportsIndex, blue: typing.SupportsInt | typing.SupportsIndex) -> int:
    """
    A color as displays take it: 5 bits of red, 6 of green and 5 of blue. Each is 0 to 255.
    """
