"""
Assembly labels and angle ranges of the planar linkages (espp.FiveBar, espp.FourBar).
"""
from __future__ import annotations
import typing
__all__: list[str] = ['AngleRange', 'AngleRangef', 'Bend', 'Link', 'Side']
class Bend:
    """
    Which way a knee bends: the link after it turns counter-clockwise or clockwise from the link before it.
    
    Members:
    
      Ccw
    
      Cw
    """
    Ccw: typing.ClassVar[Bend]
    Cw: typing.ClassVar[Bend]
    __members__: typing.ClassVar[dict[str, Bend]]
    @typing.overload
    def __eq__(self, other: Bend) -> bool:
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
    def __ne__(self, other: Bend) -> bool:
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
class Side:
    """
    The side of a directed line a point is on.
    
    Members:
    
      Left
    
      Right
    """
    Left: typing.ClassVar[Side]
    Right: typing.ClassVar[Side]
    __members__: typing.ClassVar[dict[str, Side]]
    @typing.overload
    def __eq__(self, other: Side) -> bool:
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
    def __ne__(self, other: Side) -> bool:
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
class Link:
    """
    The moving links of a four-bar other than the crank.
    
    Members:
    
      Coupler
    
      Rocker
    """
    Coupler: typing.ClassVar[Link]
    Rocker: typing.ClassVar[Link]
    __members__: typing.ClassVar[dict[str, Link]]
    @typing.overload
    def __eq__(self, other: Link) -> bool:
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
    def __ne__(self, other: Link) -> bool:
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
class AngleRange:
    """
    A range of angles taken modulo 2 pi (a range across +-pi works), in double.
    """
    def __copy__(self) -> AngleRange:
        ...
    def __deepcopy__(self, memo: dict) -> AngleRange:
        ...
    def __init__(self, *, min: typing.SupportsFloat | typing.SupportsIndex = -3.141592653589793, max: typing.SupportsFloat | typing.SupportsIndex = 3.141592653589793) -> None:
        ...
    def __repr__(self) -> str:
        ...
    def contains(self, angle: typing.SupportsFloat | typing.SupportsIndex, margin: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> bool:
        """
        Whether an angle (rad, any number of turns) is inside the range; margin (rad) is how far past either end still counts. The ends are inside, to rounding.
        """
    def is_valid(self) -> bool:
        """
        Both finite and min <= max.
        """
    @property
    def max(self) -> float:
        """
        rad (>= min)
        """
    @max.setter
    def max(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def min(self) -> float:
        """
        rad
        """
    @min.setter
    def min(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
class AngleRangef:
    """
    A range of angles taken modulo 2 pi, in float.
    """
    def __copy__(self) -> AngleRangef:
        ...
    def __deepcopy__(self, memo: dict) -> AngleRangef:
        ...
    def __init__(self, *, min: typing.SupportsFloat | typing.SupportsIndex = -3.1415927410125732, max: typing.SupportsFloat | typing.SupportsIndex = 3.1415927410125732) -> None:
        ...
    def __repr__(self) -> str:
        ...
    def contains(self, angle: typing.SupportsFloat | typing.SupportsIndex, margin: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> bool:
        """
        Whether an angle (rad, any number of turns) is inside the range; margin (rad) is how far past either end still counts. The ends are inside, to rounding.
        """
    def is_valid(self) -> bool:
        """
        Both finite and min <= max.
        """
    @property
    def max(self) -> float:
        """
        rad (>= min)
        """
    @max.setter
    def max(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def min(self) -> float:
        """
        rad
        """
    @min.setter
    def min(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
