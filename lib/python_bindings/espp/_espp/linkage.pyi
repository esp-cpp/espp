"""
Assembly labels and angle ranges of the planar linkages (espp.FiveBar, espp.FourBar).
"""
from __future__ import annotations
import collections.abc
import typing
__all__: list[str] = ['AngleRange', 'AngleRangef', 'Bend', 'Body', 'Clearance', 'Clearancef', 'Conditioning', 'Conditioningf', 'Frame', 'Framef', 'HoldingTorque', 'HoldingTorquef', 'JointRange', 'JointRangef', 'JointRegion', 'JointRegionf', 'Link', 'Part', 'Partf', 'Point', 'PointRegion', 'PointRegionf', 'PointSide', 'PointSidef', 'Reason', 'Side', 'gap']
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
    def depth(self, angle: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        How far inside the range an angle is, rad: the turn to the nearer end, < 0 outside; infinite for a range of a whole turn or more.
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
    def depth(self, angle: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        How far inside the range an angle is, rad: the turn to the nearer end, < 0 outside; infinite for a range of a whole turn or more.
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
class Point:
    """
    A point of a linkage.
    
    Members:
    
      Tool
    
      Joint
    
      PivotA
    
      PivotB
    
      KneeA
    
      KneeB
    
      CrankPin
    """
    CrankPin: typing.ClassVar[Point]
    Joint: typing.ClassVar[Point]
    KneeA: typing.ClassVar[Point]
    KneeB: typing.ClassVar[Point]
    PivotA: typing.ClassVar[Point]
    PivotB: typing.ClassVar[Point]
    Tool: typing.ClassVar[Point]
    __members__: typing.ClassVar[dict[str, Point]]
    @typing.overload
    def __eq__(self, other: Point) -> bool:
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
    def __ne__(self, other: Point) -> bool:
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
class Body:
    """
    What a part is fixed to: the ground, a link (its frame starts at the end nearer the pivot, x along it), or the tool without turning with it.
    
    Members:
    
      Ground
    
      Tool
    
      ProximalA
    
      DistalA
    
      ProximalB
    
      DistalB
    
      Crank
    
      Coupler
    
      Rocker
    """
    Coupler: typing.ClassVar[Body]
    Crank: typing.ClassVar[Body]
    DistalA: typing.ClassVar[Body]
    DistalB: typing.ClassVar[Body]
    Ground: typing.ClassVar[Body]
    ProximalA: typing.ClassVar[Body]
    ProximalB: typing.ClassVar[Body]
    Rocker: typing.ClassVar[Body]
    Tool: typing.ClassVar[Body]
    __members__: typing.ClassVar[dict[str, Body]]
    @typing.overload
    def __eq__(self, other: Body) -> bool:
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
    def __ne__(self, other: Body) -> bool:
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
class Reason:
    """
    What refused a pose.
    
    Members:
    
      Inside
    
      Invalid
    
      NoPose
    
      Stops
    
      Limit
    """
    Inside: typing.ClassVar[Reason]
    Invalid: typing.ClassVar[Reason]
    Limit: typing.ClassVar[Reason]
    NoPose: typing.ClassVar[Reason]
    Stops: typing.ClassVar[Reason]
    __members__: typing.ClassVar[dict[str, Reason]]
    @typing.overload
    def __eq__(self, other: Reason) -> bool:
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
    def __ne__(self, other: Reason) -> bool:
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
class Frame:
    """
    Where a body is in the linkage's plane.
    """
    def __copy__(self) -> Frame:
        ...
    def __deepcopy__(self, memo: dict) -> Frame:
        ...
    def __init__(self, *, origin: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), along: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (1.0, 0.0)) -> None:
        ...
    def __repr__(self) -> str:
        ...
    def to_body(self, point: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float]:
        """
        A point of the plane, in the body.
        """
    def to_plane(self, point: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float]:
        """
        A point of the body, in the plane.
        """
    @property
    def along(self) -> tuple[float, float]:
        """
        its x axis, a unit vector (y is a quarter turn on)
        """
    @along.setter
    def along(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
        ...
    @property
    def origin(self) -> tuple[float, float]:
        """
        its origin, (u, v)
        """
    @origin.setter
    def origin(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
        ...
class Part:
    """
    The shape of something fixed to a link or to the ground, seen in the linkage's plane: one point a pin, two a bar, three or more a closed outline, convex or not, with radius added all round.
    """
    @staticmethod
    def from_drawing(body: Body, frame: Frame, drawn: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]], radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> Part:
        """
        A part given as drawn in one pose of the machine: frame is where its body is in that pose (a workspace's frame()), drawn its outline in the plane.
        """
    def __copy__(self) -> Part:
        ...
    def __deepcopy__(self, memo: dict) -> Part:
        ...
    def __init__(self, *, body: Body = Body.Ground, outline: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]] = [], radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __repr__(self) -> str:
        ...
    def is_valid(self) -> bool:
        """
        Finite, with at least one point; an outline of three or more encloses an area.
        """
    @property
    def body(self) -> Body:
        """
        what it is fixed to
        """
    @body.setter
    def body(self, arg0: Body) -> None:
        ...
    @property
    def outline(self) -> list[tuple[float, float]]:
        """
        corners in its body's frame, (x, y)
        """
    @outline.setter
    def outline(self, arg1: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]]) -> None:
        ...
    @property
    def radius(self) -> float:
        """
        added all round, >= 0
        """
    @radius.setter
    def radius(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
class Framef:
    """
    Where a body is in the linkage's plane.
    """
    def __copy__(self) -> Framef:
        ...
    def __deepcopy__(self, memo: dict) -> Framef:
        ...
    def __init__(self, *, origin: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), along: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (1.0, 0.0)) -> None:
        ...
    def __repr__(self) -> str:
        ...
    def to_body(self, point: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float]:
        """
        A point of the plane, in the body.
        """
    def to_plane(self, point: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float]:
        """
        A point of the body, in the plane.
        """
    @property
    def along(self) -> tuple[float, float]:
        """
        its x axis, a unit vector (y is a quarter turn on)
        """
    @along.setter
    def along(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
        ...
    @property
    def origin(self) -> tuple[float, float]:
        """
        its origin, (u, v)
        """
    @origin.setter
    def origin(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
        ...
class Partf:
    """
    The shape of something fixed to a link or to the ground, seen in the linkage's plane: one point a pin, two a bar, three or more a closed outline, convex or not, with radius added all round.
    """
    @staticmethod
    def from_drawing(body: Body, frame: Framef, drawn: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]], radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> Partf:
        """
        A part given as drawn in one pose of the machine: frame is where its body is in that pose (a workspace's frame()), drawn its outline in the plane.
        """
    def __copy__(self) -> Partf:
        ...
    def __deepcopy__(self, memo: dict) -> Partf:
        ...
    def __init__(self, *, body: Body = Body.Ground, outline: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]] = [], radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __repr__(self) -> str:
        ...
    def is_valid(self) -> bool:
        """
        Finite, with at least one point; an outline of three or more encloses an area.
        """
    @property
    def body(self) -> Body:
        """
        what it is fixed to
        """
    @body.setter
    def body(self, arg0: Body) -> None:
        ...
    @property
    def outline(self) -> list[tuple[float, float]]:
        """
        corners in its body's frame, (x, y)
        """
    @outline.setter
    def outline(self, arg1: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]]) -> None:
        ...
    @property
    def radius(self) -> float:
        """
        added all round, >= 0
        """
    @radius.setter
    def radius(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
class JointRange:
    """
    A driven joint's travel. Margin: rad.
    """
    def __copy__(self) -> JointRange:
        ...
    def __deepcopy__(self, memo: dict) -> JointRange:
        ...
    def __init__(self, *, joint: typing.SupportsInt | typing.SupportsIndex = 0, range: AngleRange) -> None:
        ...
    @property
    def joint(self) -> int:
        """
        0 for q_a (or the crank), 1 for q_b
        """
    @joint.setter
    def joint(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def range(self) -> AngleRange:
        """
        modulo 2 pi
        """
    @range.setter
    def range(self, arg0: AngleRange) -> None:
        ...
class JointRegion:
    """
    The joint angles a five-bar may have together: an outline in the plane of (q_a, q_b). Margin: rad.
    """
    def __copy__(self) -> JointRegion:
        ...
    def __deepcopy__(self, memo: dict) -> JointRegion:
        ...
    def __init__(self, *, outline: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]] = []) -> None:
        ...
    @property
    def outline(self) -> list[tuple[float, float]]:
        """
        corners (q_a, q_b), rad
        """
    @outline.setter
    def outline(self, arg1: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]]) -> None:
        ...
class PointRegion:
    """
    Where a point of the linkage (the tool) may be, or with keep_out may not: an outline in the plane. Margin: length.
    """
    def __copy__(self) -> PointRegion:
        ...
    def __deepcopy__(self, memo: dict) -> PointRegion:
        ...
    def __init__(self, *, point: Point = Point.Tool, outline: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]] = [], keep_out: bool = False) -> None:
        ...
    @property
    def keep_out(self) -> bool:
        """
        keep the point outside it instead
        """
    @keep_out.setter
    def keep_out(self, arg0: bool) -> None:
        ...
    @property
    def outline(self) -> list[tuple[float, float]]:
        """
        corners in the plane, (u, v)
        """
    @outline.setter
    def outline(self, arg1: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]]) -> None:
        ...
    @property
    def point(self) -> Point:
        """
        the point kept in it
        """
    @point.setter
    def point(self, arg0: Point) -> None:
        ...
class PointSide:
    """
    The side of the line from one point through another that a third stays on, for links a pin keeps from passing. Margin: length.
    """
    def __copy__(self) -> PointSide:
        ...
    def __deepcopy__(self, memo: dict) -> PointSide:
        ...
    def __init__(self, *, start: Point = Point.PivotA, end: Point = Point.KneeA, point: Point = Point.KneeB, side: Side = Side.Left) -> None:
        ...
    @property
    def end(self) -> Point:
        """
        and goes through here, on past both
        """
    @end.setter
    def end(self, arg0: Point) -> None:
        ...
    @property
    def point(self) -> Point:
        """
        the point kept on one side of it
        """
    @point.setter
    def point(self, arg0: Point) -> None:
        ...
    @property
    def side(self) -> Side:
        """
        that side, looking from start to end
        """
    @side.setter
    def side(self, arg0: Side) -> None:
        ...
    @property
    def start(self) -> Point:
        """
        the line starts here
        """
    @start.setter
    def start(self, arg0: Point) -> None:
        ...
class Clearance:
    """
    Two parts that must not touch. Margin: length, the gap between them.
    """
    def __copy__(self) -> Clearance:
        ...
    def __deepcopy__(self, memo: dict) -> Clearance:
        ...
    def __init__(self, *, a: Part, b: Part) -> None:
        ...
    @property
    def a(self) -> Part:
        """
        one part
        """
    @a.setter
    def a(self, arg0: Part) -> None:
        ...
    @property
    def b(self) -> Part:
        """
        the other, on another body
        """
    @b.setter
    def b(self, arg0: Part) -> None:
        ...
class Conditioning:
    """
    How far to stay from the singular poses, as |sin| of the angle between two links (0 in line, 1 square). Margin: a sine.
    """
    def __copy__(self) -> Conditioning:
        ...
    def __deepcopy__(self, memo: dict) -> Conditioning:
        ...
    def __init__(self, *, holding: typing.SupportsFloat | typing.SupportsIndex = 0.0, moving: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    @property
    def holding(self) -> float:
        """
        at least this between the links that hold the joint: low, a load on the tool can move it against the motors
        """
    @holding.setter
    def holding(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def moving(self) -> float:
        """
        at least this between each driven link and the next: low, a tool speed takes a fast motor
        """
    @moving.setter
    def moving(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
class HoldingTorque:
    """
    The joint torques a load may need, held still. Margin: torque.
    """
    def __copy__(self) -> HoldingTorque:
        ...
    def __deepcopy__(self, memo: dict) -> HoldingTorque:
        ...
    def __init__(self, *, force: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), max: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0)) -> None:
        ...
    @property
    def force(self) -> tuple[float, float]:
        """
        the force the tool applies: to hold a weight m g pulling -v, (0, m g)
        """
    @force.setter
    def force(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
        ...
    @property
    def max(self) -> tuple[float, float]:
        """
        the most each joint can hold, > 0 (the first for a four-bar's crank)
        """
    @max.setter
    def max(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
        ...
class JointRangef:
    """
    A driven joint's travel. Margin: rad.
    """
    def __copy__(self) -> JointRangef:
        ...
    def __deepcopy__(self, memo: dict) -> JointRangef:
        ...
    def __init__(self, *, joint: typing.SupportsInt | typing.SupportsIndex = 0, range: AngleRangef) -> None:
        ...
    @property
    def joint(self) -> int:
        """
        0 for q_a (or the crank), 1 for q_b
        """
    @joint.setter
    def joint(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def range(self) -> AngleRangef:
        """
        modulo 2 pi
        """
    @range.setter
    def range(self, arg0: AngleRangef) -> None:
        ...
class JointRegionf:
    """
    The joint angles a five-bar may have together: an outline in the plane of (q_a, q_b). Margin: rad.
    """
    def __copy__(self) -> JointRegionf:
        ...
    def __deepcopy__(self, memo: dict) -> JointRegionf:
        ...
    def __init__(self, *, outline: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]] = []) -> None:
        ...
    @property
    def outline(self) -> list[tuple[float, float]]:
        """
        corners (q_a, q_b), rad
        """
    @outline.setter
    def outline(self, arg1: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]]) -> None:
        ...
class PointRegionf:
    """
    Where a point of the linkage (the tool) may be, or with keep_out may not: an outline in the plane. Margin: length.
    """
    def __copy__(self) -> PointRegionf:
        ...
    def __deepcopy__(self, memo: dict) -> PointRegionf:
        ...
    def __init__(self, *, point: Point = Point.Tool, outline: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]] = [], keep_out: bool = False) -> None:
        ...
    @property
    def keep_out(self) -> bool:
        """
        keep the point outside it instead
        """
    @keep_out.setter
    def keep_out(self, arg0: bool) -> None:
        ...
    @property
    def outline(self) -> list[tuple[float, float]]:
        """
        corners in the plane, (u, v)
        """
    @outline.setter
    def outline(self, arg1: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]]) -> None:
        ...
    @property
    def point(self) -> Point:
        """
        the point kept in it
        """
    @point.setter
    def point(self, arg0: Point) -> None:
        ...
class PointSidef:
    """
    The side of the line from one point through another that a third stays on, for links a pin keeps from passing. Margin: length.
    """
    def __copy__(self) -> PointSidef:
        ...
    def __deepcopy__(self, memo: dict) -> PointSidef:
        ...
    def __init__(self, *, start: Point = Point.PivotA, end: Point = Point.KneeA, point: Point = Point.KneeB, side: Side = Side.Left) -> None:
        ...
    @property
    def end(self) -> Point:
        """
        and goes through here, on past both
        """
    @end.setter
    def end(self, arg0: Point) -> None:
        ...
    @property
    def point(self) -> Point:
        """
        the point kept on one side of it
        """
    @point.setter
    def point(self, arg0: Point) -> None:
        ...
    @property
    def side(self) -> Side:
        """
        that side, looking from start to end
        """
    @side.setter
    def side(self, arg0: Side) -> None:
        ...
    @property
    def start(self) -> Point:
        """
        the line starts here
        """
    @start.setter
    def start(self, arg0: Point) -> None:
        ...
class Clearancef:
    """
    Two parts that must not touch. Margin: length, the gap between them.
    """
    def __copy__(self) -> Clearancef:
        ...
    def __deepcopy__(self, memo: dict) -> Clearancef:
        ...
    def __init__(self, *, a: Partf, b: Partf) -> None:
        ...
    @property
    def a(self) -> Partf:
        """
        one part
        """
    @a.setter
    def a(self, arg0: Partf) -> None:
        ...
    @property
    def b(self) -> Partf:
        """
        the other, on another body
        """
    @b.setter
    def b(self, arg0: Partf) -> None:
        ...
class Conditioningf:
    """
    How far to stay from the singular poses, as |sin| of the angle between two links (0 in line, 1 square). Margin: a sine.
    """
    def __copy__(self) -> Conditioningf:
        ...
    def __deepcopy__(self, memo: dict) -> Conditioningf:
        ...
    def __init__(self, *, holding: typing.SupportsFloat | typing.SupportsIndex = 0.0, moving: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    @property
    def holding(self) -> float:
        """
        at least this between the links that hold the joint: low, a load on the tool can move it against the motors
        """
    @holding.setter
    def holding(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def moving(self) -> float:
        """
        at least this between each driven link and the next: low, a tool speed takes a fast motor
        """
    @moving.setter
    def moving(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
class HoldingTorquef:
    """
    The joint torques a load may need, held still. Margin: torque.
    """
    def __copy__(self) -> HoldingTorquef:
        ...
    def __deepcopy__(self, memo: dict) -> HoldingTorquef:
        ...
    def __init__(self, *, force: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), max: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0)) -> None:
        ...
    @property
    def force(self) -> tuple[float, float]:
        """
        the force the tool applies: to hold a weight m g pulling -v, (0, m g)
        """
    @force.setter
    def force(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
        ...
    @property
    def max(self) -> tuple[float, float]:
        """
        the most each joint can hold, > 0 (the first for a four-bar's crank)
        """
    @max.setter
    def max(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
        ...
@typing.overload
def gap(a: Part, frame_a: Frame, b: Part, frame_b: Frame) -> float:
    """
    The gap between two parts, < 0 when they overlap: by how far, or -inf when there is no telling which way is out. The parts may belong to different linkages in one plane.
    """
@typing.overload
def gap(a: Partf, frame_a: Framef, b: Partf, frame_b: Framef) -> float:
    """
    The gap between two parts, < 0 when they overlap: by how far, or -inf when there is no telling which way is out. The parts may belong to different linkages in one plane.
    """
