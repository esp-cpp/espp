"""
Themed pages and controls for render2d.
"""
from __future__ import annotations
import collections.abc
import espp._espp.render2d
import typing
__all__: list[str] = ['Display', 'Key', 'Page', 'Status', 'Theme', 'Visibility']
class Key:
    """
    Members:
    
      Previous
    
      Next
    
      Activate
    """
    Activate: typing.ClassVar[Key]
    Next: typing.ClassVar[Key]
    Previous: typing.ClassVar[Key]
    __members__: typing.ClassVar[dict[str, Key]]
    @typing.overload
    def __eq__(self, other: Key) -> bool:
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
    def __ne__(self, other: Key) -> bool:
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
class Visibility:
    """
    Members:
    
      Enabled
    
      Disabled
    
      Hidden
    """
    Disabled: typing.ClassVar[Visibility]
    Enabled: typing.ClassVar[Visibility]
    Hidden: typing.ClassVar[Visibility]
    __members__: typing.ClassVar[dict[str, Visibility]]
    @typing.overload
    def __eq__(self, other: Visibility) -> bool:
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
    def __ne__(self, other: Visibility) -> bool:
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
class Theme:
    """
    RGB565 colors copied when constructing a display.
    """
    def __init__(self, background: typing.SupportsInt | typing.SupportsIndex = 0, header: typing.SupportsInt | typing.SupportsIndex = 50463, footer: typing.SupportsInt | typing.SupportsIndex = 64840, accent: typing.SupportsInt | typing.SupportsIndex = 65235, muted: typing.SupportsInt | typing.SupportsIndex = 39732, text: typing.SupportsInt | typing.SupportsIndex = 65534) -> None:
        ...
    @property
    def accent(self) -> int:
        ...
    @accent.setter
    def accent(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def background(self) -> int:
        ...
    @background.setter
    def background(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def footer(self) -> int:
        ...
    @footer.setter
    def footer(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def header(self) -> int:
        ...
    @header.setter
    def header(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def muted(self) -> int:
        ...
    @muted.setter
    def muted(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def text(self) -> int:
        ...
    @text.setter
    def text(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
class Page:
    """
    A string ID, title and optional action button.
    """
    def __init__(self, id: str, title: str, button: str = '', action: str | None = None) -> None:
        ...
    @property
    def action(self) -> str | None:
        ...
    @property
    def button(self) -> str:
        ...
    @property
    def id(self) -> str:
        ...
    @property
    def title(self) -> str:
        ...
class Status:
    """
    Labels and input state for one picture.
    """
    action: Visibility
    badge: str
    message: str
    pressed: Key | None
    tag: str
    def __init__(self, badge: str = '', message: str = '', tag: str = '', action: Visibility = Visibility.Enabled, pressed: Key | None = None, badge_color: typing.SupportsInt | typing.SupportsIndex | None = None, tick: typing.SupportsInt | typing.SupportsIndex | None = None) -> None:
        ...
    @property
    def badge_color(self) -> int | None:
        ...
    @badge_color.setter
    def badge_color(self, arg0: typing.SupportsInt | typing.SupportsIndex | None) -> None:
        ...
    @property
    def tick(self) -> int | None:
        ...
    @tick.setter
    def tick(self, arg0: typing.SupportsInt | typing.SupportsIndex | None) -> None:
        ...
class Display:
    """
    Page navigation shared by logical keys and taps.
    """
    def __init__(self, width: typing.SupportsInt | typing.SupportsIndex, height: typing.SupportsInt | typing.SupportsIndex, pages: collections.abc.Sequence[Page], theme: Theme = ..., navigation: bool = True, font: espp._espp.render2d.Font | None = None) -> None:
        ...
    def draw_frame(self, renderer: espp._espp.render2d.Renderer, status: Status = ...) -> None:
        """
        Draw the controls around your content between begin() and picture().
        """
    def hit_test(self, x: typing.SupportsInt | typing.SupportsIndex, y: typing.SupportsInt | typing.SupportsIndex, status: Status = ...) -> Key | None:
        """
        Look up a key without pressing it.
        """
    def press(self, key: Key, status: Status = ...) -> str | None:
        """
        Navigate or return the requested action ID.
        """
    def select(self, id: str) -> bool:
        ...
    def tap(self, x: typing.SupportsInt | typing.SupportsIndex, y: typing.SupportsInt | typing.SupportsIndex, status: Status = ...) -> str | None:
        """
        Press the key at (x, y).
        """
    @property
    def body(self) -> tuple[int, int, int, int]:
        """
        Content rectangle (x, y, width, height).
        """
    @property
    def current(self) -> str:
        """
        Selected page ID.
        """
