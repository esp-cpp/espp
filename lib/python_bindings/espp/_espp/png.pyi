"""
Reads PNG pictures.
"""
from __future__ import annotations
import collections.abc
import typing
import typing_extensions
__all__: list[str] = ['Info', 'decode', 'info']
class Info:
    """
    What there is to know of a picture before it is decoded.
    """
    def __repr__(self) -> str:
        ...
    @property
    def height(self) -> int:
        """
        Pixels
        """
    @property
    def transparent(self) -> bool:
        """
        Whether some pixels may be
        """
    @property
    def width(self) -> int:
        """
        Pixels
        """
def decode(data: typing_extensions.Buffer) -> tuple[int, int, bytes]:
    """
    Decode a picture: its width, its height, and red, green, blue and how opaque it is for each pixel, a byte each. Raises ValueError for what cannot be read.
    """
def info(data: typing_extensions.Buffer) -> Info | None:
    """
    Look at the beginning of a file. None if it is no PNG.
    """
