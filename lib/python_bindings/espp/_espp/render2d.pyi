"""
A small 2D renderer that needs no frame buffer. x is to the right and y down, so angles are clockwise.
"""
from __future__ import annotations
import collections.abc
import espp._espp.collision
import typing
import typing_extensions
__all__: list[str] = ['Arc', 'Camera', 'Counts', 'Font', 'Image', 'Renderer', 'TileMap', 'digits48', 'font16', 'font24', 'font32', 'rgb565', 'small_font']
class Image:
    """
    A picture of any size.
    """
    def __init__(self, width: typing.SupportsInt | typing.SupportsIndex, height: typing.SupportsInt | typing.SupportsIndex, pixels: typing_extensions.Buffer, *, holes: bool = False, palette: typing_extensions.Buffer | None = None, bits: typing.SupportsInt | typing.SupportsIndex = 8) -> None:
        """
        pixels: red, green, blue and how opaque, a byte each, row by row, as png.decode() gives them. holes: leave out those that are less than half opaque. palette: up to 256 colors, four such bytes for each, which can be more or less transparent; those that there are not are black. Then pixels are the numbers of them, a byte each, or with bits=4 and up to 16 colors two in a byte, the left one in its upper half, and without a gap between the rows.
        """
    def __repr__(self) -> str:
        ...
    def part(self, x: typing.SupportsInt | typing.SupportsIndex, y: typing.SupportsInt | typing.SupportsIndex, width: typing.SupportsInt | typing.SupportsIndex, height: typing.SupportsInt | typing.SupportsIndex) -> Image:
        """
        A part of it, such as one of the many pictures on a sheet. x, y: its top left pixel.
        """
    def with_palette(self, palette: typing_extensions.Buffer) -> Image:
        """
        The same image with other colors. It takes no pixels of its own.
        """
    @property
    def height(self) -> int:
        ...
    @property
    def width(self) -> int:
        ...
class TileMap:
    """
    A large picture that is made of small ones: each number in the map is one of the tiles on a sheet.
    """
    def __init__(self, columns: typing.SupportsInt | typing.SupportsIndex, rows: typing.SupportsInt | typing.SupportsIndex, tiles: typing_extensions.Buffer, sheet: Image, *, tile_width: typing.SupportsInt | typing.SupportsIndex = 16, tile_height: typing.SupportsInt | typing.SupportsIndex = 16, empty: typing.SupportsInt | typing.SupportsIndex | None = None, repeat: bool = False) -> None:
        """
        tiles: which tile, a byte for each, row by row from the top. sheet: the tiles, side by side and then row by row; number 0 is at the top left. empty: the number for which there is nothing. repeat: whether it goes on for ever, each way.
        """
    def __repr__(self) -> str:
        ...
    @property
    def columns(self) -> int:
        """
        How many tiles there are next to each other
        """
    @property
    def height(self) -> int:
        """
        Pixels
        """
    @property
    def rows(self) -> int:
        """
        And one below the other
        """
    @property
    def width(self) -> int:
        """
        Pixels
        """
class Font:
    """
    A font. One of your own has letters that are all as wide, up to 8 pixels.
    """
    def __init__(self, width: typing.SupportsInt | typing.SupportsIndex, height: typing.SupportsInt | typing.SupportsIndex, lines: typing_extensions.Buffer, *, first: str = ' ') -> None:
        """
        width: from one letter to the next. height: from one line of text to the next. lines: a byte for each line of a letter, with its leftmost pixel in the highest bit, and one letter after the other. first: the first letter that it has, one of ASCII. For one that it has not it takes this one.
        """
    def __repr__(self) -> str:
        ...
    def size_of(self, text: str, size: typing.SupportsInt | typing.SupportsIndex = 1) -> tuple[float, float]:
        """
        The width of the longest line of a text and the height of all, pixels. size: how large it is written, 2 is twice as wide and high.
        """
    @property
    def height(self) -> int:
        """
        From one line of text to the next.
        """
    @property
    def width(self) -> int:
        """
        From one letter to the next, or 0 if they are not all as wide: see size_of().
        """
class Arc:
    """
    A ring or a disk, or the part of one that is between two angles, such as for a gauge.
    """
    def __init__(self, *, inner: typing.SupportsFloat | typing.SupportsIndex = 0.0, outer: typing.SupportsFloat | typing.SupportsIndex = 1.0, start: typing.SupportsFloat | typing.SupportsIndex = 0.0, sweep: typing.SupportsFloat | typing.SupportsIndex = 6.2831854820251465, center: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0)) -> None:
        """
        inner: the radius of the hole in the middle, 0 if there is none. outer: the radius of all of it. start: where it begins, clockwise from the right, rad. sweep: how far it goes on clockwise, or the other way if it is less than 0, rad; a full turn or more is all the way round. center: where its middle is in the body that has it.
        """
    def __repr__(self) -> str:
        ...
    @property
    def center(self) -> tuple[float, float]:
        ...
    @property
    def inner(self) -> float:
        ...
    @property
    def outer(self) -> float:
        ...
    @property
    def start(self) -> float:
        ...
    @property
    def sweep(self) -> float:
        ...
class Camera:
    """
    Where the scene is seen from. As it is at first, one unit of the world is one pixel, and its (0, 0) is the top left corner of the picture.
    """
    def __init__(self, at: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), on: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), *, zoom: typing.SupportsFloat | typing.SupportsIndex = 1.0, angle: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        at: a place in the world. on: where in the picture that is, pixels from its top left corner. zoom: how many pixels one unit of the world has. angle: how far the camera is turned about that place, clockwise, rad.
        """
    def __repr__(self) -> str:
        ...
    @property
    def angle(self) -> float:
        ...
    @property
    def at(self) -> tuple[float, float]:
        ...
    @property
    def on(self) -> tuple[float, float]:
        ...
    @property
    def zoom(self) -> float:
        ...
class Counts:
    """
    What there was to do for a picture.
    """
    @property
    def drawn(self) -> int:
        """
        Those of things that are in the picture
        """
    @property
    def left_out(self) -> int:
        """
        Those for which there was no room, or that have too many corners
        """
    @property
    def things(self) -> int:
        """
        The calls of draw() and those that begin with draw_
        """
class Renderer:
    """
    Draws with the code that runs on a microcontroller: begin() a picture, draw() what is in it, and get the picture() or one strip after another. What is drawn later covers what was drawn before. What there is no room for is left out: see counts.
    """
    def __init__(self, width: typing.SupportsInt | typing.SupportsIndex = 320, height: typing.SupportsInt | typing.SupportsIndex = 240, *, strip_height: typing.SupportsInt | typing.SupportsIndex = 40, max_things: typing.SupportsInt | typing.SupportsIndex = 128, max_corners: typing.SupportsInt | typing.SupportsIndex = 256, max_letters: typing.SupportsInt | typing.SupportsIndex = 256, background: typing.SupportsInt | typing.SupportsIndex | None = 0) -> None:
        """
        max_things, max_corners, max_letters: how much there is room for in a picture, up to 16777216 of each. A box has 4 corners, a line 2, a part of a ring 3, and a polyline as many as it has points. background: the color where there is nothing, or None to draw over something else.
        """
    def begin(self, camera: Camera | None = None) -> None:
        """
        Begin a new picture: nothing is in it.
        """
    def clip(self, area: tuple[typing.SupportsInt | typing.SupportsIndex, typing.SupportsInt | typing.SupportsIndex, typing.SupportsInt | typing.SupportsIndex, typing.SupportsInt | typing.SupportsIndex] | None = None) -> None:
        """
        Draw only in a part of the picture from now on, until the next begin(): x, y, width and height in pixels of the picture, whatever the camera, or None for all of it.
        """
    @typing.overload
    def draw(self, image: Image, frame: espp._espp.collision.Frame2f | None = None, *, scale: typing.SupportsFloat | typing.SupportsIndex = 1.0, flip_x: bool = False, flip_y: bool = False, opacity: typing.SupportsFloat | typing.SupportsIndex = 1.0) -> bool:
        """
        Draw an image. frame: where its middle is, and how it is turned. flip_x: left and right the other way round. Returns whether any of it is to be seen.
        """
    @typing.overload
    def draw(self, map: TileMap, at: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), *, scale: typing.SupportsFloat | typing.SupportsIndex = 1.0, opacity: typing.SupportsFloat | typing.SupportsIndex = 1.0) -> bool:
        """
        Draw a tile map. at: where its top left corner is.
        """
    @typing.overload
    def draw(self, shape: espp._espp.collision.Ball2f | espp._espp.collision.Capsule2f | espp._espp.collision.Box2f | espp._espp.collision.Hull2f | Arc, frame: espp._espp.collision.Frame2f | None = None, *, color: typing.SupportsInt | typing.SupportsIndex = 65535, opacity: typing.SupportsFloat | typing.SupportsIndex = 1.0, outline: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> bool:
        """
        Draw a shape of espp.collision, with smooth edges: a ball, a capsule, a box, or a hull of up to 16 points; or an Arc. frame: where the body is that has it. outline: how wide a line along its edge is drawn, on its inner side, or 0 for all of it. (It does not count for an Arc.)
        """
    def draw_gradient(self, area: tuple[typing.SupportsInt | typing.SupportsIndex, typing.SupportsInt | typing.SupportsIndex, typing.SupportsInt | typing.SupportsIndex, typing.SupportsInt | typing.SupportsIndex], top: typing.SupportsInt | typing.SupportsIndex, bottom: typing.SupportsInt | typing.SupportsIndex, *, opacity: typing.SupportsFloat | typing.SupportsIndex = 1.0) -> bool:
        """
        Fill a rectangle with colors from one at its top to one at its bottom, such as a sky. area: x, y, width and height in pixels of the picture, whatever the camera.
        """
    def draw_line(self, start: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], end: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], width: typing.SupportsFloat | typing.SupportsIndex = 1.0, *, color: typing.SupportsInt | typing.SupportsIndex = 65535, opacity: typing.SupportsFloat | typing.SupportsIndex = 1.0) -> bool:
        """
        Draw a line with round ends. Whole numbers are between two pixels: one along y = 10.5 that is 1 wide is one row.
        """
    def draw_polyline(self, points: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]], width: typing.SupportsFloat | typing.SupportsIndex = 1.0, frame: espp._espp.collision.Frame2f | None = None, *, color: typing.SupportsInt | typing.SupportsIndex = 65535, opacity: typing.SupportsFloat | typing.SupportsIndex = 1.0) -> bool:
        """
        Draw lines from each point to the next, with round ends and corners, as one thing. For one that is closed the last point is the first one. frame: where the body is that has the points.
        """
    def draw_text(self, text: str, at: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], *, color: typing.SupportsInt | typing.SupportsIndex = 65535, opacity: typing.SupportsFloat | typing.SupportsIndex = 1.0, size: typing.SupportsInt | typing.SupportsIndex = 1, font: Font | None = None) -> bool:
        """
        Write a text, which can have several lines. It is always upright, and as large as size says, whatever the camera. at: where its top left corner is. font: small_font if it is None, which has the letters of ASCII. font16, font24 and font32 have smooth edges, and also signs such as those for degrees, micro and arrows. digits48 has only digits and what goes with them. (Any letter that is not ASCII counts as two or more for max_letters, as it has that many bytes.)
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
        Whether anything in a strip is not as it was when that was rendered the last time, by render() or by picture(). Keep the images that you draw again: once one that was drawn is gone, all strips count as changed when the next new one is drawn. It says nothing of what the picture is drawn over.
        """
    def lines(self, strip: typing.SupportsInt | typing.SupportsIndex) -> int:
        """
        How many lines a strip has
        """
    def look(self, camera: Camera | None = None) -> None:
        """
        Go on with another camera, for what is drawn from now on: such as none for a score that stays where it is while the scene moves.
        """
    def picture(self, over: typing_extensions.Buffer | None = None) -> bytes:
        """
        All of the picture: red, green and blue for each pixel, a byte each. over: what to draw over, if there is no background: such a picture, as that of a render3d.Renderer. Without it that is black.
        """
    def render(self, strip: typing.SupportsInt | typing.SupportsIndex, over: typing_extensions.Buffer | None = None) -> bytes:
        """
        One strip of the picture: two bytes for each pixel, as rgb565() has it, with the low one first. over: what to draw over, if there is no background: such a strip, as that of a render3d.Renderer. Without it that is black.
        """
    def to_picture(self, place: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float]:
        """
        Where a place in the world is in the picture, pixels from its top left corner.
        """
    def to_world(self, place: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float]:
        """
        Which place in the world is seen at one in the picture, such as where it is touched.
        """
    @property
    def clip_area(self) -> tuple[int, int, int, int]:
        """
        The part of the picture that is drawn in. Keep it to go back to it with clip().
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
def rgb565(red: typing.SupportsInt | typing.SupportsIndex, green: typing.SupportsInt | typing.SupportsIndex, blue: typing.SupportsInt | typing.SupportsIndex) -> int:
    """
    A color as displays take it: 5 bits of red, 6 of green and 5 of blue. Each is 0 to 255.
    """
digits48: Font
font16: Font
font24: Font
font32: Font
small_font: Font
