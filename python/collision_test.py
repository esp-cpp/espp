"""Test of the collision bindings: espp.collision, in 2D and 3D, double and float.

Checks through python: distances and depths worked out by hand, every pair of shapes both
ways round, frames against the turn written out here, hints, limits, what is not a shape,
that nothing can be changed behind a caller's back, copies and reprs.

Exit code 0 on full pass, 1 on any failure.
"""

import copy
import math
import sys

import espp

collision = espp.collision

failures = 0


def check(cond, what):
    global failures
    if not cond:
        failures += 1
        print(f"FAIL: {what}")


def near(a, b, tol):
    return abs(a - b) <= tol


def near_points(a, b, tol):
    return len(a) == len(b) and all(near(x, y, tol) for x, y in zip(a, b))


def raises(exception, call):
    """Whether call() raises the exception."""
    try:
        call()
    except exception:
        return True
    return False


Known = collision.Known


def of(name, suffix):
    return getattr(collision, name + suffix)


def test_plane(s, tol):
    Frame, Ball, Box, Capsule, Hull = (of(n, s) for n in ("Frame", "Ball", "Box", "Capsule", "Hull"))
    box, wheel = Box((0.2, 0.1)), Ball(radius=0.05)
    found = collision.distance(box, Frame(), wheel, Frame((0.5, 0.5)))
    check(found.known == Known.Exactly, f"{s}: known")
    check(near(found.distance, 0.45, tol), f"{s}: distance {found.distance}")
    check(near_points(found.normal, (0.6, 0.8), tol), f"{s}: normal {found.normal}")
    check(near_points(found.on_a, (0.2, 0.1), tol), f"{s}: on_a {found.on_a}")
    check(near_points(found.on_b, (0.47, 0.46), tol), f"{s}: on_b {found.on_b}")
    check(found.steps > 0, f"{s}: steps")
    # the same rectangle in other words, a quarter turn on
    turned = Frame((0, 0), yaw=math.pi / 2)
    corners = [(-0.1, -0.2), (0.1, 0.2), (0.1, -0.2), (-0.1, 0.2)]
    for other in (Hull(corners), Box((0.1, 0.2)), Hull(corners + [(0, 0)])):
        d = collision.distance(other, turned, wheel, Frame((0.5, 0.5))).distance
        check(near(d, 0.45, 2 * tol), f"{s}: {other}: {d}")
    # a bar over it
    bar = Capsule((-1, 0), (1, 0), radius=0.01)
    check(near(collision.distance(box, Frame(), bar, Frame((0, 0.2))).distance, 0.09, tol),
          f"{s}: a bar")
    frame = Frame((1, 2), yaw=0.5)
    c, z = math.cos(0.5), math.sin(0.5)
    check(near_points(frame.to_world((3, 4)), (1 + 3 * c - 4 * z, 2 + 3 * z + 4 * c), 10 * tol),
          f"{s}: to_world")
    check(near_points(frame.to_body(frame.to_world((3, 4))), (3, 4), 10 * tol), f"{s}: to_body")
    check(near_points(frame.along, (c, z), tol), f"{s}: along")


def test_space(s, tol):
    Frame, Ball, Box, Capsule = (of(n, s) for n in ("Frame", "Ball", "Box", "Capsule"))
    found = collision.distance(Box((0.2, 0.1, 0.3)), Frame(), Ball(radius=0.05),
                               Frame((0.5, 0.5, 0.1)))
    check(near(found.distance, 0.45, tol), f"{s}: distance {found.distance}")
    check(near_points(found.on_b, (0.47, 0.46, 0.1), tol), f"{s}: on_b {found.on_b}")
    # a seat that swivels beside a post
    seat = Box((0.2, 0.2, 0.02))
    post = Capsule((0.26, 0, -1), (0.26, 0, 1), radius=0.02)
    for degrees, keeps in ((0, True), (5, True), (45, False)):
        half = math.radians(degrees) / 2
        at = Frame(rotation=(math.cos(half), 0, 0, math.sin(half)))
        check(collision.are_apart(seat, at, post, Frame(), 0.01) == keeps, f"{s}: {degrees} deg")
        check(near_points(at.axes[0], (math.cos(2 * half), math.sin(2 * half), 0), tol),
              f"{s}: axes")
    # a body fixed to another
    tilt = Frame((0, 0, 1), rotation=(math.sqrt(0.5), 0, math.sqrt(0.5), 0))
    inner = Frame((1, 0, 0))
    both = tilt.compose(inner)
    check(near_points(both.origin, (0, 0, 0), 2 * tol), f"{s}: compose {both.origin}")
    check(near_points(both.seen_from(tilt).origin, (1, 0, 0), 2 * tol), f"{s}: seen_from")
    check(raises(ValueError, lambda: Frame(rotation=(1, 1, 0, 0))), f"{s}: not a unit quaternion")


def test_every_pair(s, tol):
    dims = int(s[0])
    pad = (0,) * (dims - 1)
    Frame = of("Frame", s)
    shapes = [
        of("Ball", s)(radius=0.1),
        of("Capsule", s)((0.08, *pad), (-0.08, *pad), radius=0.02),
        of("Box", s)((0.1,) * dims),
        of("Hull", s)([(0.09, *pad), (-0.04, 0.02, *pad[1:]), (-0.04, -0.02, *pad[1:])], radius=0.01),
    ]
    reach = [(0.1, 0.1), (0.1, 0.1), (0.1, 0.1), (0.1, 0.05)]  # along +x and -x
    for a, (right, _) in zip(shapes, reach):
        for b, (_, left) in zip(shapes, reach):
            there = Frame((1, *pad))
            hint = of("Hint", s)()
            found = collision.distance(a, Frame(), b, there, hint=hint)
            back = collision.distance(b, there, a, Frame())
            what = f"{s}: {a} and {b}"
            check(near(found.distance, 1 - right - left, tol), f"{what}: {found}")
            check(near(back.distance, found.distance, tol), f"{what}: the other way round")
            check(near_points(hint.direction, found.normal, tol), f"{what}: the hint")
            again = collision.distance(a, Frame(), b, there, enough=0.5, hint=hint)
            check(again.known == Known.AtLeast and again.steps == 1, f"{what}: {again}")
            check(collision.are_apart(a, Frame(), b, there, 0.7, hint=hint), f"{what}: kept")
            check(not collision.are_apart(a, Frame(), b, there, 0.96), f"{what}: not kept")
            # overlapping: how deep, as the least way along any axis or so, and out again by it
            near_by = Frame((0.01, *pad))
            deep = collision.signed_distance(a, Frame(), b, near_by)
            check(deep.known == Known.Exactly and -0.25 < deep.distance < 0, f"{what}: {deep}")
            out = Frame([x - n * deep.distance for x, n in zip(near_by.origin, deep.normal)])
            check(near(collision.signed_distance(a, Frame(), b, out).distance, 0, 10 * tol),
                  f"{what}: out again")
            check(near_points(deep.on_b, [p + n * deep.distance
                                          for p, n in zip(deep.on_a, deep.normal)], 10 * tol),
                  f"{what}: the points {deep.on_a} {deep.on_b}")
            check(near(collision.signed_distance(a, Frame(), b, there).distance, found.distance, tol),
                  f"{what}: as distance() when they are apart")
            inside = collision.distance(a, Frame(), b, Frame((0.01, *pad)))
            check(inside.distance < 0, f"{what}: inside {inside}")
            check(not collision.are_apart(a, Frame(), b, Frame((0.01, *pad))), f"{what}: inside")


def test_depth(s, tol):
    pad = (0,) * (int(s[0]) - 1)
    Box, Ball, Frame = of("Box", s), of("Ball", s), of("Frame", s)
    box = Box((1,) * int(s[0]))
    for other, x, deep in ((box, 1.75, 0.25), (box, 0, 2), (Ball(radius=0.1), 0.5, 0.6),
                           (Box((0.1,) * int(s[0]), radius=0.05), 0.5, 0.65)):
        hint = of("Hint", s)()
        found = collision.signed_distance(box, Frame(), other, Frame((x, *pad)), hint=hint)
        check(near(found.distance, -deep, tol), f"{s}: {other} at {x}: {found}")
        check(found.known == Known.Exactly, f"{s}: {other}: {found}")
        check(near_points(hint.direction, found.normal, tol), f"{s}: {other}: the hint")
    found = collision.signed_distance(box, Frame(), Ball(radius=0.1), Frame((0.5, *pad)))
    check(near_points(found.normal, (1, *pad), tol), f"{s}: normal {found.normal}")
    check(near_points(found.on_a, (1, *pad), tol), f"{s}: on_a {found.on_a}")
    check(near_points(found.on_b, (0.4, *pad), tol), f"{s}: on_b {found.on_b}")
    # less than that is not measured
    part = collision.signed_distance(box, Frame(), box, Frame((1.5, *pad)), enough=-0.6)
    check(part.distance >= -0.6 and part.known == Known.AtLeast, f"{s}: enough: {part}")


def test_flat(s):
    # with no thickness two that lie in each other only touch: it takes no way to part them
    pad = (0,) * (int(s[0]) - 1)
    Capsule, Frame = of("Capsule", s), of("Frame", s)
    for radius, apart in ((0, True), (1e-3, False)):
        line = Capsule((-1, *pad), (1, *pad), radius=radius)
        check(collision.are_apart(line, Frame(), line, Frame((0.5, *pad))) == apart,
              f"{s}: lines with a radius of {radius}")


def test_contacts(s, tol):
    dims = int(s[0])
    zero, size = (0,) * dims, (0.25,) * dims
    Ball, Box, Frame, Hint = (of(n, s) for n in ("Ball", "Box", "Frame", "Hint"))
    # a crate that is 1 mm deep in the floor, which it touches at its corners
    ground = Box((5, 0.5, 5)[:dims], center=(0, -0.5, 0)[:dims])
    crate, there = Box(size), Frame((1, 0.249, 2)[:dims])
    hint = Hint()
    for _ in range(2):
        found = collision.contacts(ground, Frame(), crate, there, within=0.005, hint=hint)
        check(found.known == Known.Overlap or found.known == Known.Exactly, f"{s}: {found.known}")
        check(near_points(found.normal, (0, 1, 0)[:dims], 10 * tol), f"{s}: normal {found.normal}")
        check(len(found) == len(found.contacts) == 2 ** (dims - 1), f"{s}: {found}")
        corners = {tuple(round(x, 2) for x in (c.position[0], *c.position[2:])) for c in found.contacts}
        beside = {(0.75, 1.75), (0.75, 2.25), (1.25, 1.75), (1.25, 2.25)} if dims == 3 else {(0.75,), (1.25,)}
        check(corners == beside, f"{s}: corners {corners}")
        check(all(near(c.distance, -0.001, 10 * tol) and near(c.position[1], -0.0005, 10 * tol)
                  for c in found.contacts), f"{s}: {found.contacts}")
    # the other way round, a ball, and two that are too far from each other
    check(near(collision.contacts(crate, there, ground, Frame(), within=0.005).normal[1], -1, tol),
          f"{s}: contacts the other way round")
    above = Frame((0, 0.102, 0)[:dims])
    ball = Ball(radius=0.1)
    one = collision.contacts(ground, Frame(), ball, above, within=0.005)
    check(len(one) == len(one.contacts) == len(list(one)) == 1, f"{s}: a ball")
    check(near_points(one.contacts[0].position, (0, 0.001, 0)[:dims], 10 * tol), f"{s}: {one.contacts}")
    # one that is tilted a little: the first place is the deepest
    half = 0.002
    tilted = (Frame((0, 0.249), yaw=2 * half) if dims == 2
              else Frame((0, 0.249, 0), rotation=(math.cos(half), 0, 0, math.sin(half))))
    found_there = collision.contacts(ground, Frame(), crate, tilted, within=0.005)
    places = found_there.contacts
    check([repr(c) for c in found_there] == [repr(c) for c in places], f"{s}: one after another")
    distances = [c.distance for c in places]
    check(len(places) == 2 ** (dims - 1) and distances[0] == min(distances) and max(distances) - distances[0] > 0.001,
          f"{s}: the deepest is the first: {distances}")
    check(places[0].position[0] < 0, f"{s}: which is at the left: {places}")
    check(len(collision.contacts(ground, Frame(), ball, above)) == 0, f"{s}: it does not touch")
    check(len(collision.contacts(ground, Frame(), Ball(radius=math.nan), above)) == 0, f"{s}: no ball")
    check(raises(TypeError, lambda: collision.contacts(None, Frame(), ball, above)), f"{s}: contacts of None")
    check(repr(copy.copy(found)) == repr(found) and s in repr(found) and s in repr(found.contacts[0]),
          f"{s}: {found!r}")


def test_values(s):
    dims = int(s[0])
    zero = (0,) * dims
    Ball, Hull, Capsule, Frame = (of(n, s) for n in ("Ball", "Hull", "Capsule", "Frame"))
    ball = Ball(radius=0.1)
    check(raises(ValueError, lambda: Hull([])), f"{s}: a hull of nothing")
    check(raises(AttributeError, lambda: setattr(ball, "radius", 1.0)), f"{s}: a shape is final")
    check(raises(AttributeError, lambda: setattr(Frame(), "origin", zero)), f"{s}: a frame is final")
    check(raises(TypeError, lambda: Ball((0,) * (5 - dims))), f"{s}: the other number of numbers")
    other = ("3" if dims == 2 else "2") + s[1]
    check(raises(TypeError, lambda: collision.distance(ball, Frame(), of("Ball", other)(), Frame())),
          f"{s}: a shape of the other kind")
    check(raises(TypeError, lambda: collision.distance(None, Frame(), ball, Frame())), f"{s}: None")
    zero, lost = (0,) * dims, (0,) * (dims - 1) + (math.nan,)
    for wrong in (Ball(radius=math.nan), Ball(radius=-1), Hull([lost]), Hull([zero, lost, zero]),
                  Capsule(zero, lost), Capsule(lost, zero)):
        found = collision.distance(ball, Frame(), wrong, Frame((1,) * dims))
        check(found.known == Known.Nothing and found.distance == -math.inf, f"{s}: {wrong}: {found}")
        check(min([0.5, found.distance]) < 0.01, f"{s}: {wrong}: the nearest of two")
        check(not collision.are_apart(ball, Frame(), wrong, Frame((1,) * dims)), f"{s}: {wrong}")
        deep = collision.signed_distance(ball, Frame(), wrong, Frame())
        check(deep.known == Known.Nothing and deep.distance == -math.inf, f"{s}: {wrong}: {deep}")
    hull = Hull([zero, (1,) * dims], radius=0.5)
    points = hull.points
    points.append(zero)
    check(len(hull.points) == 2, f"{s}: its points are a copy")
    for value in (ball, hull, Frame(), of("Hint", s)(), of("Box", s)(zero),
                  of("Capsule", s)(zero, zero), collision.distance(ball, Frame(), hull, Frame())):
        check(s in repr(value) and repr(copy.copy(value)) == repr(value)
              and repr(copy.deepcopy(value)) == repr(value), f"{s}: {value!r}")


for tolerance, precision in ((1e-9, "d"), (1e-6, "f")):
    test_plane("2" + precision, tolerance)
    test_space("3" + precision, tolerance)
    for dimensions in "23":
        test_every_pair(dimensions + precision, tolerance)
        test_depth(dimensions + precision, 4 * tolerance)
        test_flat(dimensions + precision)
        test_contacts(dimensions + precision, tolerance)
        test_values(dimensions + precision)

# in float it is rounded as on a microcontroller
D, F = collision.distance, collision
in_double = D(F.Ball2d((0.1, 0)), F.Frame2d(), F.Ball2d(), F.Frame2d((0.4, 0))).distance
in_float = D(F.Ball2f((0.1, 0)), F.Frame2f(), F.Ball2f(), F.Frame2f((0.4, 0))).distance
check(in_double != in_float and near(in_double, in_float, 1e-7), "float rounds")

if failures:
    print(f"{failures} failures")
    sys.exit(1)
print("collision: all checks passed")
