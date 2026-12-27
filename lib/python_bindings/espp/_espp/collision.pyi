"""
Convex shapes, in the plane and in space, and how far apart they are or how deep in each other.
"""
from __future__ import annotations
import collections.abc
import typing
__all__: list[str] = ['Ball2d', 'Ball2f', 'Ball3d', 'Ball3f', 'Box2d', 'Box2f', 'Box3d', 'Box3f', 'Capsule2d', 'Capsule2f', 'Capsule3d', 'Capsule3f', 'Contact2d', 'Contact2f', 'Contact3d', 'Contact3f', 'Contacts2d', 'Contacts2f', 'Contacts3d', 'Contacts3f', 'Distance2d', 'Distance2f', 'Distance3d', 'Distance3f', 'Frame2d', 'Frame2f', 'Frame3d', 'Frame3f', 'Hint2d', 'Hint2f', 'Hint3d', 'Hint3f', 'Hull2d', 'Hull2f', 'Hull3d', 'Hull3f', 'Known', 'are_apart', 'contacts', 'distance', 'signed_distance']
class Known:
    """
    What a distance is worth.
    
    Members:
    
      Nothing : Something is not finite, or has no size
    
      Exactly : They are that far apart, but for rounding
    
      AtLeast : They are that far apart or further
    
      Overlap : Their cores overlap; how deep signed_distance() tells
    """
    AtLeast: typing.ClassVar[Known]
    Exactly: typing.ClassVar[Known]
    Nothing: typing.ClassVar[Known]
    Overlap: typing.ClassVar[Known]
    __members__: typing.ClassVar[dict[str, Known]]
    @typing.overload
    def __eq__(self, other: Known) -> bool:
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
    def __ne__(self, other: Known) -> bool:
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
class Frame2d:
    """
    Where a body is, and which way it is turned.
    """
    def __copy__(self) -> Frame2d:
        ...
    def __deepcopy__(self, memo: dict) -> Frame2d:
        ...
    def __init__(self, origin: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), *, yaw: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        Where the body is, and how far it is turned, rad counter-clockwise.
        """
    def __repr__(self) -> str:
        ...
    def compose(self, inner: Frame2d) -> Frame2d:
        """
        A frame given in this one's, in the world: a body that is fixed to another.
        """
    def seen_from(self, other: Frame2d) -> Frame2d:
        """
        This frame, as it is seen from another one.
        """
    def to_body(self, point: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float]:
        """
        A point in the world, in the body's frame.
        """
    def to_world(self, point: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float]:
        """
        A point of the body, in the world.
        """
    @property
    def along(self) -> tuple[float, float]:
        """
        Its x axis, a unit vector
        """
    @property
    def origin(self) -> tuple[float, float]:
        """
        Its origin
        """
class Ball2d:
    """
    A circle in the plane, a sphere in space; with no radius, a point.
    """
    def __copy__(self) -> Ball2d:
        ...
    def __deepcopy__(self, memo: dict) -> Ball2d:
        ...
    def __init__(self, center: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), *, radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def center(self) -> tuple[float, float]:
        """
        In the body's frame
        """
    @property
    def radius(self) -> float:
        ...
class Capsule2d:
    """
    All that is within a radius of a line: a bar with round ends.
    """
    def __copy__(self) -> Capsule2d:
        ...
    def __deepcopy__(self, memo: dict) -> Capsule2d:
        ...
    def __init__(self, start: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], end: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], *, radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def end(self) -> tuple[float, float]:
        """
        The other end
        """
    @property
    def radius(self) -> float:
        ...
    @property
    def start(self) -> tuple[float, float]:
        """
        One end of the line, in the body's frame
        """
class Box2d:
    """
    A rectangle in the plane, a box in space, its sides along the body's axes.
    """
    def __copy__(self) -> Box2d:
        ...
    def __deepcopy__(self, memo: dict) -> Box2d:
        ...
    def __init__(self, half: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], *, center: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        half: half of its size along each axis. radius: added all round.
        """
    def __repr__(self) -> str:
        ...
    @property
    def center(self) -> tuple[float, float]:
        """
        In the body's frame
        """
    @property
    def half(self) -> tuple[float, float]:
        """
        Half of its size along each axis
        """
    @property
    def radius(self) -> float:
        """
        Added all round
        """
class Hull2d:
    """
    The convex hull of a few points, in any order: a polygon in the plane, a polyhedron in space.
    """
    def __copy__(self) -> Hull2d:
        ...
    def __deepcopy__(self, memo: dict) -> Hull2d:
        ...
    def __init__(self, points: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]], *, radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        points: in the body's frame, one at least. radius: added all round.
        """
    def __repr__(self) -> str:
        ...
    @property
    def points(self) -> list[tuple[float, float]]:
        """
        The points, in the body's frame (a copy)
        """
    @property
    def radius(self) -> float:
        """
        Added all round
        """
class Hint2d:
    """
    The direction in which two shapes were apart the last time. Keep one for each pair, and give it to distance() or are_apart() again.
    """
    def __copy__(self) -> Hint2d:
        ...
    def __deepcopy__(self, memo: dict) -> Hint2d:
        ...
    def __init__(self, direction: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0)) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def direction(self) -> tuple[float, float]:
        """
        In the world; zero for none
        """
class Distance2d:
    """
    How far apart two shapes are.
    """
    def __copy__(self) -> Distance2d:
        ...
    def __deepcopy__(self, memo: dict) -> Distance2d:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def distance(self) -> float:
        """
        Between their surfaces, and never more than it is; minus infinity when nothing is known
        """
    @property
    def known(self) -> Known:
        """
        What the distance is worth
        """
    @property
    def normal(self) -> tuple[float, float]:
        """
        From the first shape to the second, a unit vector
        """
    @property
    def on_a(self) -> tuple[float, float]:
        """
        The nearest point of the first shape, with Known.Exactly; when they overlap, the one that is furthest in the second
        """
    @property
    def on_b(self) -> tuple[float, float]:
        """
        And of the second
        """
    @property
    def steps(self) -> int:
        """
        How many steps that took
        """
class Contact2d:
    """
    A place where two shapes touch.
    """
    def __copy__(self) -> Contact2d:
        ...
    def __deepcopy__(self, memo: dict) -> Contact2d:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def distance(self) -> float:
        """
        How far they are apart there, along the normal; below 0 that deep in each other
        """
    @property
    def position(self) -> tuple[float, float]:
        """
        In the world, half way between the two surfaces
        """
class Contacts2d:
    """
    Where two shapes touch: a crate on a floor does at its four corners.
    """
    def __copy__(self) -> Contacts2d:
        ...
    def __deepcopy__(self, memo: dict) -> Contacts2d:
        ...
    def __iter__(self) -> collections.abc.Iterator[Contact2d]:
        ...
    def __len__(self) -> int:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def contacts(self) -> list[Contact2d]:
        """
        The places; the first of them is the deepest
        """
    @property
    def known(self) -> Known:
        """
        What is known of them, as for a distance
        """
    @property
    def normal(self) -> tuple[float, float]:
        """
        From the first shape to the second, a unit vector
        """
class Frame3d:
    """
    Where a body is, and which way it is turned.
    """
    def __copy__(self) -> Frame3d:
        ...
    def __deepcopy__(self, memo: dict) -> Frame3d:
        ...
    def __init__(self, origin: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0, 0.0), *, rotation: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (1.0, 0.0, 0.0, 0.0)) -> None:
        """
        Where the body is, and how it is turned: a unit quaternion (w, x, y, z).
        """
    def __repr__(self) -> str:
        ...
    def compose(self, inner: Frame3d) -> Frame3d:
        """
        A frame given in this one's, in the world: a body that is fixed to another.
        """
    def seen_from(self, other: Frame3d) -> Frame3d:
        """
        This frame, as it is seen from another one.
        """
    def to_body(self, point: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float, float]:
        """
        A point in the world, in the body's frame.
        """
    def to_world(self, point: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float, float]:
        """
        A point of the body, in the world.
        """
    @property
    def axes(self) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
        """
        Its x, y and z axes: unit vectors
        """
    @property
    def origin(self) -> tuple[float, float, float]:
        """
        Its origin
        """
class Ball3d:
    """
    A circle in the plane, a sphere in space; with no radius, a point.
    """
    def __copy__(self) -> Ball3d:
        ...
    def __deepcopy__(self, memo: dict) -> Ball3d:
        ...
    def __init__(self, center: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0, 0.0), *, radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def center(self) -> tuple[float, float, float]:
        """
        In the body's frame
        """
    @property
    def radius(self) -> float:
        ...
class Capsule3d:
    """
    All that is within a radius of a line: a bar with round ends.
    """
    def __copy__(self) -> Capsule3d:
        ...
    def __deepcopy__(self, memo: dict) -> Capsule3d:
        ...
    def __init__(self, start: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], end: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], *, radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def end(self) -> tuple[float, float, float]:
        """
        The other end
        """
    @property
    def radius(self) -> float:
        ...
    @property
    def start(self) -> tuple[float, float, float]:
        """
        One end of the line, in the body's frame
        """
class Box3d:
    """
    A rectangle in the plane, a box in space, its sides along the body's axes.
    """
    def __copy__(self) -> Box3d:
        ...
    def __deepcopy__(self, memo: dict) -> Box3d:
        ...
    def __init__(self, half: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], *, center: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0, 0.0), radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        half: half of its size along each axis. radius: added all round.
        """
    def __repr__(self) -> str:
        ...
    @property
    def center(self) -> tuple[float, float, float]:
        """
        In the body's frame
        """
    @property
    def half(self) -> tuple[float, float, float]:
        """
        Half of its size along each axis
        """
    @property
    def radius(self) -> float:
        """
        Added all round
        """
class Hull3d:
    """
    The convex hull of a few points, in any order: a polygon in the plane, a polyhedron in space.
    """
    def __copy__(self) -> Hull3d:
        ...
    def __deepcopy__(self, memo: dict) -> Hull3d:
        ...
    def __init__(self, points: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]], *, radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        points: in the body's frame, one at least. radius: added all round.
        """
    def __repr__(self) -> str:
        ...
    @property
    def points(self) -> list[tuple[float, float, float]]:
        """
        The points, in the body's frame (a copy)
        """
    @property
    def radius(self) -> float:
        """
        Added all round
        """
class Hint3d:
    """
    The direction in which two shapes were apart the last time. Keep one for each pair, and give it to distance() or are_apart() again.
    """
    def __copy__(self) -> Hint3d:
        ...
    def __deepcopy__(self, memo: dict) -> Hint3d:
        ...
    def __init__(self, direction: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0, 0.0)) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def direction(self) -> tuple[float, float, float]:
        """
        In the world; zero for none
        """
class Distance3d:
    """
    How far apart two shapes are.
    """
    def __copy__(self) -> Distance3d:
        ...
    def __deepcopy__(self, memo: dict) -> Distance3d:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def distance(self) -> float:
        """
        Between their surfaces, and never more than it is; minus infinity when nothing is known
        """
    @property
    def known(self) -> Known:
        """
        What the distance is worth
        """
    @property
    def normal(self) -> tuple[float, float, float]:
        """
        From the first shape to the second, a unit vector
        """
    @property
    def on_a(self) -> tuple[float, float, float]:
        """
        The nearest point of the first shape, with Known.Exactly; when they overlap, the one that is furthest in the second
        """
    @property
    def on_b(self) -> tuple[float, float, float]:
        """
        And of the second
        """
    @property
    def steps(self) -> int:
        """
        How many steps that took
        """
class Contact3d:
    """
    A place where two shapes touch.
    """
    def __copy__(self) -> Contact3d:
        ...
    def __deepcopy__(self, memo: dict) -> Contact3d:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def distance(self) -> float:
        """
        How far they are apart there, along the normal; below 0 that deep in each other
        """
    @property
    def position(self) -> tuple[float, float, float]:
        """
        In the world, half way between the two surfaces
        """
class Contacts3d:
    """
    Where two shapes touch: a crate on a floor does at its four corners.
    """
    def __copy__(self) -> Contacts3d:
        ...
    def __deepcopy__(self, memo: dict) -> Contacts3d:
        ...
    def __iter__(self) -> collections.abc.Iterator[Contact3d]:
        ...
    def __len__(self) -> int:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def contacts(self) -> list[Contact3d]:
        """
        The places; the first of them is the deepest
        """
    @property
    def known(self) -> Known:
        """
        What is known of them, as for a distance
        """
    @property
    def normal(self) -> tuple[float, float, float]:
        """
        From the first shape to the second, a unit vector
        """
class Frame2f:
    """
    Where a body is, and which way it is turned.
    """
    def __copy__(self) -> Frame2f:
        ...
    def __deepcopy__(self, memo: dict) -> Frame2f:
        ...
    def __init__(self, origin: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), *, yaw: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        Where the body is, and how far it is turned, rad counter-clockwise.
        """
    def __repr__(self) -> str:
        ...
    def compose(self, inner: Frame2f) -> Frame2f:
        """
        A frame given in this one's, in the world: a body that is fixed to another.
        """
    def seen_from(self, other: Frame2f) -> Frame2f:
        """
        This frame, as it is seen from another one.
        """
    def to_body(self, point: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float]:
        """
        A point in the world, in the body's frame.
        """
    def to_world(self, point: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float]:
        """
        A point of the body, in the world.
        """
    @property
    def along(self) -> tuple[float, float]:
        """
        Its x axis, a unit vector
        """
    @property
    def origin(self) -> tuple[float, float]:
        """
        Its origin
        """
class Ball2f:
    """
    A circle in the plane, a sphere in space; with no radius, a point.
    """
    def __copy__(self) -> Ball2f:
        ...
    def __deepcopy__(self, memo: dict) -> Ball2f:
        ...
    def __init__(self, center: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), *, radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def center(self) -> tuple[float, float]:
        """
        In the body's frame
        """
    @property
    def radius(self) -> float:
        ...
class Capsule2f:
    """
    All that is within a radius of a line: a bar with round ends.
    """
    def __copy__(self) -> Capsule2f:
        ...
    def __deepcopy__(self, memo: dict) -> Capsule2f:
        ...
    def __init__(self, start: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], end: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], *, radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def end(self) -> tuple[float, float]:
        """
        The other end
        """
    @property
    def radius(self) -> float:
        ...
    @property
    def start(self) -> tuple[float, float]:
        """
        One end of the line, in the body's frame
        """
class Box2f:
    """
    A rectangle in the plane, a box in space, its sides along the body's axes.
    """
    def __copy__(self) -> Box2f:
        ...
    def __deepcopy__(self, memo: dict) -> Box2f:
        ...
    def __init__(self, half: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], *, center: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        half: half of its size along each axis. radius: added all round.
        """
    def __repr__(self) -> str:
        ...
    @property
    def center(self) -> tuple[float, float]:
        """
        In the body's frame
        """
    @property
    def half(self) -> tuple[float, float]:
        """
        Half of its size along each axis
        """
    @property
    def radius(self) -> float:
        """
        Added all round
        """
class Hull2f:
    """
    The convex hull of a few points, in any order: a polygon in the plane, a polyhedron in space.
    """
    def __copy__(self) -> Hull2f:
        ...
    def __deepcopy__(self, memo: dict) -> Hull2f:
        ...
    def __init__(self, points: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]], *, radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        points: in the body's frame, one at least. radius: added all round.
        """
    def __repr__(self) -> str:
        ...
    @property
    def points(self) -> list[tuple[float, float]]:
        """
        The points, in the body's frame (a copy)
        """
    @property
    def radius(self) -> float:
        """
        Added all round
        """
class Hint2f:
    """
    The direction in which two shapes were apart the last time. Keep one for each pair, and give it to distance() or are_apart() again.
    """
    def __copy__(self) -> Hint2f:
        ...
    def __deepcopy__(self, memo: dict) -> Hint2f:
        ...
    def __init__(self, direction: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0)) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def direction(self) -> tuple[float, float]:
        """
        In the world; zero for none
        """
class Distance2f:
    """
    How far apart two shapes are.
    """
    def __copy__(self) -> Distance2f:
        ...
    def __deepcopy__(self, memo: dict) -> Distance2f:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def distance(self) -> float:
        """
        Between their surfaces, and never more than it is; minus infinity when nothing is known
        """
    @property
    def known(self) -> Known:
        """
        What the distance is worth
        """
    @property
    def normal(self) -> tuple[float, float]:
        """
        From the first shape to the second, a unit vector
        """
    @property
    def on_a(self) -> tuple[float, float]:
        """
        The nearest point of the first shape, with Known.Exactly; when they overlap, the one that is furthest in the second
        """
    @property
    def on_b(self) -> tuple[float, float]:
        """
        And of the second
        """
    @property
    def steps(self) -> int:
        """
        How many steps that took
        """
class Contact2f:
    """
    A place where two shapes touch.
    """
    def __copy__(self) -> Contact2f:
        ...
    def __deepcopy__(self, memo: dict) -> Contact2f:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def distance(self) -> float:
        """
        How far they are apart there, along the normal; below 0 that deep in each other
        """
    @property
    def position(self) -> tuple[float, float]:
        """
        In the world, half way between the two surfaces
        """
class Contacts2f:
    """
    Where two shapes touch: a crate on a floor does at its four corners.
    """
    def __copy__(self) -> Contacts2f:
        ...
    def __deepcopy__(self, memo: dict) -> Contacts2f:
        ...
    def __iter__(self) -> collections.abc.Iterator[Contact2f]:
        ...
    def __len__(self) -> int:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def contacts(self) -> list[Contact2f]:
        """
        The places; the first of them is the deepest
        """
    @property
    def known(self) -> Known:
        """
        What is known of them, as for a distance
        """
    @property
    def normal(self) -> tuple[float, float]:
        """
        From the first shape to the second, a unit vector
        """
class Frame3f:
    """
    Where a body is, and which way it is turned.
    """
    def __copy__(self) -> Frame3f:
        ...
    def __deepcopy__(self, memo: dict) -> Frame3f:
        ...
    def __init__(self, origin: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0, 0.0), *, rotation: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (1.0, 0.0, 0.0, 0.0)) -> None:
        """
        Where the body is, and how it is turned: a unit quaternion (w, x, y, z).
        """
    def __repr__(self) -> str:
        ...
    def compose(self, inner: Frame3f) -> Frame3f:
        """
        A frame given in this one's, in the world: a body that is fixed to another.
        """
    def seen_from(self, other: Frame3f) -> Frame3f:
        """
        This frame, as it is seen from another one.
        """
    def to_body(self, point: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float, float]:
        """
        A point in the world, in the body's frame.
        """
    def to_world(self, point: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float, float]:
        """
        A point of the body, in the world.
        """
    @property
    def axes(self) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
        """
        Its x, y and z axes: unit vectors
        """
    @property
    def origin(self) -> tuple[float, float, float]:
        """
        Its origin
        """
class Ball3f:
    """
    A circle in the plane, a sphere in space; with no radius, a point.
    """
    def __copy__(self) -> Ball3f:
        ...
    def __deepcopy__(self, memo: dict) -> Ball3f:
        ...
    def __init__(self, center: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0, 0.0), *, radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def center(self) -> tuple[float, float, float]:
        """
        In the body's frame
        """
    @property
    def radius(self) -> float:
        ...
class Capsule3f:
    """
    All that is within a radius of a line: a bar with round ends.
    """
    def __copy__(self) -> Capsule3f:
        ...
    def __deepcopy__(self, memo: dict) -> Capsule3f:
        ...
    def __init__(self, start: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], end: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], *, radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def end(self) -> tuple[float, float, float]:
        """
        The other end
        """
    @property
    def radius(self) -> float:
        ...
    @property
    def start(self) -> tuple[float, float, float]:
        """
        One end of the line, in the body's frame
        """
class Box3f:
    """
    A rectangle in the plane, a box in space, its sides along the body's axes.
    """
    def __copy__(self) -> Box3f:
        ...
    def __deepcopy__(self, memo: dict) -> Box3f:
        ...
    def __init__(self, half: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], *, center: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0, 0.0), radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        half: half of its size along each axis. radius: added all round.
        """
    def __repr__(self) -> str:
        ...
    @property
    def center(self) -> tuple[float, float, float]:
        """
        In the body's frame
        """
    @property
    def half(self) -> tuple[float, float, float]:
        """
        Half of its size along each axis
        """
    @property
    def radius(self) -> float:
        """
        Added all round
        """
class Hull3f:
    """
    The convex hull of a few points, in any order: a polygon in the plane, a polyhedron in space.
    """
    def __copy__(self) -> Hull3f:
        ...
    def __deepcopy__(self, memo: dict) -> Hull3f:
        ...
    def __init__(self, points: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]], *, radius: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        points: in the body's frame, one at least. radius: added all round.
        """
    def __repr__(self) -> str:
        ...
    @property
    def points(self) -> list[tuple[float, float, float]]:
        """
        The points, in the body's frame (a copy)
        """
    @property
    def radius(self) -> float:
        """
        Added all round
        """
class Hint3f:
    """
    The direction in which two shapes were apart the last time. Keep one for each pair, and give it to distance() or are_apart() again.
    """
    def __copy__(self) -> Hint3f:
        ...
    def __deepcopy__(self, memo: dict) -> Hint3f:
        ...
    def __init__(self, direction: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0, 0.0)) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def direction(self) -> tuple[float, float, float]:
        """
        In the world; zero for none
        """
class Distance3f:
    """
    How far apart two shapes are.
    """
    def __copy__(self) -> Distance3f:
        ...
    def __deepcopy__(self, memo: dict) -> Distance3f:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def distance(self) -> float:
        """
        Between their surfaces, and never more than it is; minus infinity when nothing is known
        """
    @property
    def known(self) -> Known:
        """
        What the distance is worth
        """
    @property
    def normal(self) -> tuple[float, float, float]:
        """
        From the first shape to the second, a unit vector
        """
    @property
    def on_a(self) -> tuple[float, float, float]:
        """
        The nearest point of the first shape, with Known.Exactly; when they overlap, the one that is furthest in the second
        """
    @property
    def on_b(self) -> tuple[float, float, float]:
        """
        And of the second
        """
    @property
    def steps(self) -> int:
        """
        How many steps that took
        """
class Contact3f:
    """
    A place where two shapes touch.
    """
    def __copy__(self) -> Contact3f:
        ...
    def __deepcopy__(self, memo: dict) -> Contact3f:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def distance(self) -> float:
        """
        How far they are apart there, along the normal; below 0 that deep in each other
        """
    @property
    def position(self) -> tuple[float, float, float]:
        """
        In the world, half way between the two surfaces
        """
class Contacts3f:
    """
    Where two shapes touch: a crate on a floor does at its four corners.
    """
    def __copy__(self) -> Contacts3f:
        ...
    def __deepcopy__(self, memo: dict) -> Contacts3f:
        ...
    def __iter__(self) -> collections.abc.Iterator[Contact3f]:
        ...
    def __len__(self) -> int:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def contacts(self) -> list[Contact3f]:
        """
        The places; the first of them is the deepest
        """
    @property
    def known(self) -> Known:
        """
        What is known of them, as for a distance
        """
    @property
    def normal(self) -> tuple[float, float, float]:
        """
        From the first shape to the second, a unit vector
        """
@typing.overload
def are_apart(a: Ball2d | Capsule2d | Box2d | Hull2d, frame_a: Frame2d, b: Ball2d | Capsule2d | Box2d | Hull2d, frame_b: Frame2d, keep: typing.SupportsFloat | typing.SupportsIndex = 0.0, *, hint: Hint2d | None = None) -> bool:
    """
    Whether two convex shapes are `keep` apart or further.
    """
@typing.overload
def are_apart(a: Ball3d | Capsule3d | Box3d | Hull3d, frame_a: Frame3d, b: Ball3d | Capsule3d | Box3d | Hull3d, frame_b: Frame3d, keep: typing.SupportsFloat | typing.SupportsIndex = 0.0, *, hint: Hint3d | None = None) -> bool:
    """
    Whether two convex shapes are `keep` apart or further.
    """
@typing.overload
def are_apart(a: Ball2f | Capsule2f | Box2f | Hull2f, frame_a: Frame2f, b: Ball2f | Capsule2f | Box2f | Hull2f, frame_b: Frame2f, keep: typing.SupportsFloat | typing.SupportsIndex = 0.0, *, hint: Hint2f | None = None) -> bool:
    """
    Whether two convex shapes are `keep` apart or further.
    """
@typing.overload
def are_apart(a: Ball3f | Capsule3f | Box3f | Hull3f, frame_a: Frame3f, b: Ball3f | Capsule3f | Box3f | Hull3f, frame_b: Frame3f, keep: typing.SupportsFloat | typing.SupportsIndex = 0.0, *, hint: Hint3f | None = None) -> bool:
    """
    Whether two convex shapes are `keep` apart or further.
    """
@typing.overload
def contacts(a: Ball2d | Capsule2d | Box2d | Hull2d, frame_a: Frame2d, b: Ball2d | Capsule2d | Box2d | Hull2d, frame_b: Frame2d, *, within: typing.SupportsFloat | typing.SupportsIndex = 0.0, hint: Hint2d | None = None) -> Contacts2d:
    """
    All the places where two convex shapes touch, up to two in the plane and four in space, for a simulation that pushes them apart. within: how near to each other they touch already.
    """
@typing.overload
def contacts(a: Ball3d | Capsule3d | Box3d | Hull3d, frame_a: Frame3d, b: Ball3d | Capsule3d | Box3d | Hull3d, frame_b: Frame3d, *, within: typing.SupportsFloat | typing.SupportsIndex = 0.0, hint: Hint3d | None = None) -> Contacts3d:
    """
    All the places where two convex shapes touch, up to two in the plane and four in space, for a simulation that pushes them apart. within: how near to each other they touch already.
    """
@typing.overload
def contacts(a: Ball2f | Capsule2f | Box2f | Hull2f, frame_a: Frame2f, b: Ball2f | Capsule2f | Box2f | Hull2f, frame_b: Frame2f, *, within: typing.SupportsFloat | typing.SupportsIndex = 0.0, hint: Hint2f | None = None) -> Contacts2f:
    """
    All the places where two convex shapes touch, up to two in the plane and four in space, for a simulation that pushes them apart. within: how near to each other they touch already.
    """
@typing.overload
def contacts(a: Ball3f | Capsule3f | Box3f | Hull3f, frame_a: Frame3f, b: Ball3f | Capsule3f | Box3f | Hull3f, frame_b: Frame3f, *, within: typing.SupportsFloat | typing.SupportsIndex = 0.0, hint: Hint3f | None = None) -> Contacts3f:
    """
    All the places where two convex shapes touch, up to two in the plane and four in space, for a simulation that pushes them apart. within: how near to each other they touch already.
    """
@typing.overload
def distance(a: Ball2d | Capsule2d | Box2d | Hull2d, frame_a: Frame2d, b: Ball2d | Capsule2d | Box2d | Hull2d, frame_b: Frame2d, *, enough: typing.SupportsFloat | typing.SupportsIndex = ..., tolerance: typing.SupportsFloat | typing.SupportsIndex = 0.0, hint: Hint2d | None = None) -> Distance2d:
    """
    How far apart two convex shapes are. Further than `enough` they need not be measured.
    """
@typing.overload
def distance(a: Ball3d | Capsule3d | Box3d | Hull3d, frame_a: Frame3d, b: Ball3d | Capsule3d | Box3d | Hull3d, frame_b: Frame3d, *, enough: typing.SupportsFloat | typing.SupportsIndex = ..., tolerance: typing.SupportsFloat | typing.SupportsIndex = 0.0, hint: Hint3d | None = None) -> Distance3d:
    """
    How far apart two convex shapes are. Further than `enough` they need not be measured.
    """
@typing.overload
def distance(a: Ball2f | Capsule2f | Box2f | Hull2f, frame_a: Frame2f, b: Ball2f | Capsule2f | Box2f | Hull2f, frame_b: Frame2f, *, enough: typing.SupportsFloat | typing.SupportsIndex = ..., tolerance: typing.SupportsFloat | typing.SupportsIndex = 0.0, hint: Hint2f | None = None) -> Distance2f:
    """
    How far apart two convex shapes are. Further than `enough` they need not be measured.
    """
@typing.overload
def distance(a: Ball3f | Capsule3f | Box3f | Hull3f, frame_a: Frame3f, b: Ball3f | Capsule3f | Box3f | Hull3f, frame_b: Frame3f, *, enough: typing.SupportsFloat | typing.SupportsIndex = ..., tolerance: typing.SupportsFloat | typing.SupportsIndex = 0.0, hint: Hint3f | None = None) -> Distance3f:
    """
    How far apart two convex shapes are. Further than `enough` they need not be measured.
    """
@typing.overload
def signed_distance(a: Ball2d | Capsule2d | Box2d | Hull2d, frame_a: Frame2d, b: Ball2d | Capsule2d | Box2d | Hull2d, frame_b: Frame2d, *, enough: typing.SupportsFloat | typing.SupportsIndex = ..., tolerance: typing.SupportsFloat | typing.SupportsIndex = 0.0, hint: Hint2d | None = None) -> Distance2d:
    """
    As distance(), and when they overlap how deep, as a distance below 0: to move the second one by -distance along the normal takes them apart.
    """
@typing.overload
def signed_distance(a: Ball3d | Capsule3d | Box3d | Hull3d, frame_a: Frame3d, b: Ball3d | Capsule3d | Box3d | Hull3d, frame_b: Frame3d, *, enough: typing.SupportsFloat | typing.SupportsIndex = ..., tolerance: typing.SupportsFloat | typing.SupportsIndex = 0.0, hint: Hint3d | None = None) -> Distance3d:
    """
    As distance(), and when they overlap how deep, as a distance below 0: to move the second one by -distance along the normal takes them apart.
    """
@typing.overload
def signed_distance(a: Ball2f | Capsule2f | Box2f | Hull2f, frame_a: Frame2f, b: Ball2f | Capsule2f | Box2f | Hull2f, frame_b: Frame2f, *, enough: typing.SupportsFloat | typing.SupportsIndex = ..., tolerance: typing.SupportsFloat | typing.SupportsIndex = 0.0, hint: Hint2f | None = None) -> Distance2f:
    """
    As distance(), and when they overlap how deep, as a distance below 0: to move the second one by -distance along the normal takes them apart.
    """
@typing.overload
def signed_distance(a: Ball3f | Capsule3f | Box3f | Hull3f, frame_a: Frame3f, b: Ball3f | Capsule3f | Box3f | Hull3f, frame_b: Frame3f, *, enough: typing.SupportsFloat | typing.SupportsIndex = ..., tolerance: typing.SupportsFloat | typing.SupportsIndex = 0.0, hint: Hint3f | None = None) -> Distance3f:
    """
    As distance(), and when they overlap how deep, as a distance below 0: to move the second one by -distance along the normal takes them apart.
    """
