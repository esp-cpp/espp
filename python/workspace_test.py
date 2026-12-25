"""Test of the workspace bindings: FiveBarWorkspace and FourBarWorkspace (and f).

Checks the C++ results through python, on the geometries in
components/linkage/test/golden_poses.json: the STEM seat's pin rule against the
same rule written here; a move stopped by a limit, and its name; getting back in
from outside; every kind of limit, and a python function as one; the joint
error; a four-bar whose workspace settles which crank angle is meant; float
against double; the gap between parts; limits that are not usable, and that a
limit cannot be changed behind a workspace's back. Also keyword-only configs,
copies and reprs.

Exit code 0 on full pass, 1 on any failure.
"""

import copy
import json
import math
import pathlib
import sys

import espp

failures = 0


def check(cond, what):
    global failures
    if not cond:
        failures += 1
        print(f"FAIL: {what}")


def near(a, b, tol):
    return abs(a - b) <= tol


def raises(exception, call):
    """Whether call() raises the exception."""
    try:
        call()
    except exception:
        return True
    return False


lk = espp.linkage
Space = espp.FiveBarWorkspace
Reason = lk.Reason
GOLDEN = pathlib.Path(__file__).resolve().parent.parent / "components/linkage/test/golden_poses.json"
golden = {entry["name"]: entry for entry in json.loads(GOLDEN.read_text())["linkages"]}


def stem_config(cls):
    c = golden["stem_seat"]["config"]
    return cls.Config(pivot_a=tuple(c["pivot_a"]), pivot_b=tuple(c["pivot_b"]),
                      proximal_a=c["proximal_a"], distal_a=c["distal_a"],
                      proximal_b=c["proximal_b"], distal_b=c["distal_b"], tool=tuple(c["tool"]))


def rectangle(x_min, y_min, x_max, y_max):
    return [(x_min, y_min), (x_max, y_min), (x_max, y_max), (x_min, y_max)]


stem = espp.FiveBar(stem_config(espp.FiveBar))
home = stem.inverse((0.066, 0.2085))

# --- the pins that keep the STEM's cranks crossed ---------------------------------------
pins = [
    Space.Limit(name="knee B's pin on crank A",
                rule=lk.PointSide(start=lk.Point.PivotA, end=lk.Point.KneeA, point=lk.Point.KneeB,
                                  side=lk.Side.Left)),
    Space.Limit(name="knee A's pin on crank B",
                rule=lk.PointSide(start=lk.Point.PivotB, end=lk.Point.KneeB, point=lk.Point.KneeA,
                                  side=lk.Side.Right)),
]
space = Space(stem, Space.Config(limits=pins))
check(space.is_valid(), "the pins make a workspace")
agree = refused = 0
for i in range(120):
    for j in range(120):
        pose = stem.forward((math.radians(-60 + 1.5 * i), math.radians(60 + 1.5 * j)))
        if pose is None:
            continue
        (ax, ay), (bx, by) = pose.knee_a, pose.knee_b
        m2 = 0.170
        crossed = ax * by - ay * bx > 0 and (bx - m2) * ay - by * (ax - m2) < 0
        agree += space.check(pose).ok() == crossed
        refused += not crossed
        check(space.check(pose).ok() == crossed, f"the pin rule at {pose.q}")
check(agree > 1000 and refused > 10, f"checked {agree} poses, {refused} refused")

down = space.check_line(home, (0.066, 0.1))
check(not down.ok() and down.check.reason == Reason.Limit and down.check.limit == 0 and
      space.describe(down.check) == "knee B's pin on crank A", f"the floor is a pin: {down}")
check(near(down.pose.tool[1], 0.125, 0.001) and 0 < down.fraction < 1 and down.inside,
      f"125 mm up: {down.pose.tool}")
check(space.describe(space.check(home)) == "inside the workspace", "inside says so")
check(space.inverse((0.066, 0.2085)).q == home.q, "inverse() inside the workspace")
check(space.inverse((0.066, 0.12)) is None and stem.inverse((0.066, 0.12)) is not None,
      "inverse() refuses what the linkage alone would reach")

# --- found outside: back in, never further out ------------------------------------------
region = lk.PointRegion(outline=rectangle(0.0, 0.2, 0.2, 0.5))
box = Space(stem, Space.Config(limits=[Space.Limit(name="box", rule=region)]))
outside = stem.inverse((0.1, 0.19))
answer = box.check(outside)
check(not answer.ok() and near(answer.margin, -0.01, 1e-9), f"10 mm outside: {answer}")
back = box.check_line(outside, (0.1, 0.3))
check(back.ok() and not back.inside and box.check(back.pose).ok(), f"it may come back: {back}")
check(not box.check_line(outside, (0.1, 0.18)).ok(), "it may not go further out")
hold = box.check_move(outside, outside)
check(hold.ok() and not hold.inside, "it may hold still")
partway = box.check_line(outside, (0.1, 0.195))
check(partway.ok() and partway.check.reason == Reason.Returning and
      near(partway.check.margin, -0.005, 1e-9) and
      box.describe(partway.check) == "still outside, on its way back in",
      f"part of the way: {partway}")
check(back.check.reason == Reason.Inside, "all of the way")
check(bool(back) and bool(partway) and not answer and not box.check_line(outside, (0.1, 0.18)),
      "an answer is true when it is ok()")
over = box.check_move(box.inverse((0.05, 0.25)), box.inverse((0.15, 0.45)))
check(over.ok() and over.inside and over.fraction == 1, f"an ordinary move: {over}")

# --- every kind of limit, and a function --------------------------------------------------
bar = lk.Part(body=lk.Body.DistalA, outline=[(0, 0), (0.27, 0)], radius=0.015)
bracket = lk.Part(outline=rectangle(0.02, 0.10, 0.10, 0.14))
check(bar.is_valid() and bracket.body == lk.Body.Ground, "parts")
load = (0.0, 900.0)
limits = pins + [
    Space.Limit(name="crank A", rule=lk.JointRange(joint=0, range=lk.AngleRange(min=-0.3, max=1.5))),
    Space.Limit(name="joints", rule=lk.JointRegion(outline=rectangle(-0.3, 1.5, 1.5, 3.5))),
    Space.Limit(name="wall", rule=lk.PointRegion(outline=rectangle(0.3, 0, 0.5, 1), keep_out=True),
                keep=0.01),
    Space.Limit(name="bar to bracket", rule=lk.Clearance(a=bar, b=bracket), keep=0.025),
    Space.Limit(name="singular", rule=lk.Conditioning(holding=0.3, moving=0.2)),
    Space.Limit(name="torque", rule=lk.HoldingTorque(force=load, max=(300.0, 300.0))),
    Space.Limit(name="my own", rule=lambda pose: 0.45 - pose.tool[1]),
]
full = Space(stem, Space.Config(limits=limits))
check(full.is_valid(), "every kind of limit")
at = stem.inverse((0.1, 0.4))
check(full.check(at).ok(), f"inside all of them: {full.describe(full.check(at))}")
tau = stem.joint_torques(at, load)
check(near(full.margin(7, at), 300 - max(abs(t) for t in tau), 1e-9), "the torque's margin")
check(near(full.margin(4, at), 0.2 - 0.01, 1e-9), "the wall's, its keep taken off")
check(near(full.margin(8, at), 0.05, 1e-9), "the function's")
check(math.isnan(full.margin(len(limits), at)), "no such limit")
ground = lk.Frame()
gap = lk.gap(bar, full.frame(at, lk.Body.DistalA), bracket, ground)
check(near(full.margin(5, at), gap - 0.025, 1e-12) and gap > 0, f"the clearance is gap(): {gap}")
seen = {full.describe(full.check(stem.inverse(p)))
        for p in [(x / 50, y / 50) for x in range(-15, 27) for y in range(5, 29)]
        if stem.inverse(p) is not None}
check({"wall", "bar to bracket", "torque", "my own", "inside the workspace"} <= seen,
      f"limits that refuse something: {seen}")


def broken(_):
    raise RuntimeError("a function that fails")


def with_rule(rule, **kwargs):
    return Space(stem, Space.Config(limits=[Space.Limit(name="?", rule=rule, **kwargs)]))


check(raises(RuntimeError, lambda: with_rule(broken).check(home)),
      "a function's exception comes through")
check(raises(TypeError, lambda: with_rule(lambda pose: pose.tool[1] > 0.3).check(home)),
      "whether it is inside is not how far")
check(raises(TypeError, lambda: with_rule(lambda pose: None).check(home)), "nor is None")
check(raises(TypeError, lambda: with_rule(lambda pose: "far").check(home)), "nor a string")
check(with_rule(lambda pose: 1).check(home).ok(), "an int is a number")
for value in (math.nan, math.inf, -math.inf):
    check(not with_rule(lambda pose, value=value: value).check(home).ok(), f"{value} is refused")
check(with_rule(broken).config.limits[0].rule is broken, "the function comes back itself")

# --- the joint error -----------------------------------------------------------------------
careful = Space(stem, Space.Config(limits=[Space.Limit(name="box", rule=region)],
                                   joint_error=(math.radians(1), math.radians(1))))
edge = stem.inverse((0.1, 0.202))
check(box.check(edge).ok() and not careful.check(edge).ok(), "2 mm inside is not enough with 1 deg")
check(careful.check(stem.inverse((0.1, 0.3))).ok(), "100 mm is")

# --- parts drawn on the machine -----------------------------------------------------------
drawn = [home.knee_a, home.joint, home.tool]
frame = full.frame(home, lk.Body.DistalA)
part = lk.Part.from_drawing(lk.Body.DistalA, frame, drawn, radius=0.01)
check(all(math.dist(frame.to_plane(p), q) < 1e-12 for p, q in zip(part.outline, drawn)),
      "from_drawing() keeps the drawing")
check(math.dist(frame.to_body(home.knee_a), (0, 0)) < 1e-12, "a link's frame starts at its knee")
square = lk.Part(outline=rectangle(-0.1, -0.1, 0.1, 0.1))
check(near(lk.gap(square, ground, square, lk.Frame(origin=(0.3, 0))), 0.1, 1e-12), "apart")
check(near(lk.gap(square, ground, square, lk.Frame(origin=(0.19, 0))), -0.01, 1e-12), "overlapping")
check(raises(ValueError, lambda: lk.gap(square, ground, lk.Part(), ground)), "no part, no gap")

# --- a four-bar ---------------------------------------------------------------------------
c = golden["base_corner"]["config"]
corner = espp.FourBar(espp.FourBar.Config(
    pivot_a=tuple(c["pivot_a"]), pivot_b=tuple(c["pivot_b"]), crank=c["crank"],
    coupler=c["coupler"], rocker=c["rocker"], closure=lk.Side.Left, tool_link=lk.Link.Rocker,
    tool=tuple(c["tool"]), parallel_offset=tuple(c["parallel_offset"]),
    travel=lk.AngleRange(min=c["travel"][0], max=c["travel"][1])))
FourSpace = espp.FourBarWorkspace
wheel = lk.Part(body=lk.Body.Tool, outline=[(0, 0)], radius=0.108)
floor = lk.Part(outline=[(-1, -0.02), (0, -0.02)])
leg = FourSpace(corner, FourSpace.Config(
    limits=[FourSpace.Limit(name="floor", rule=lk.Clearance(a=wheel, b=floor))]))
check(leg.is_valid(), "a four-bar's workspace")
fore, x = (1.0, 0.0), -0.47
check(len(corner.inverse_all(fore, x)) == 2 and corner.inverse(fore, x) is None,
      "two crank angles, so no one answer")
meant = leg.inverse(fore, x)
check(meant is not None and meant.tool[1] > 0.088, "the workspace settles it")
ends = [corner.forward(q) for q in c["travel"]]
free = FourSpace(corner, FourSpace.Config())
check(free.check_move(ends[0], ends[1]).ok(), "from stop to stop, through the travel")
past = free.check(corner.forward(c["travel"][0] - 0.1))
check(past.reason == Reason.Stops and near(past.margin, -0.1, 1e-9), f"past the travel: {past}")
check(not hasattr(free, "check_line"), "one motor cannot follow a line")

# --- float ----------------------------------------------------------------------------------
stem_f = espp.FiveBarf(stem_config(espp.FiveBarf))
SpaceF = espp.FiveBarWorkspacef
box_f = SpaceF(stem_f, SpaceF.Config(
    limits=[SpaceF.Limit(name="box", rule=lk.PointRegionf(outline=rectangle(0.0, 0.2, 0.2, 0.5)))]))
for x in range(-4, 25):
    for y in range(15, 55):
        p = (x / 100 + 0.003, y / 100 + 0.003)
        a, b = stem.inverse(p), stem_f.inverse(p)
        if a is not None and b is not None:
            check(box.check(a).ok() == box_f.check(b).ok(), f"float and double agree at {p}")

# --- not usable: everything is refused -------------------------------------------------------
pin = lk.Part(body=lk.Body.Tool, outline=[(0, 0)])  # a point, which is never in a line
wall = lk.Part(body=lk.Body.Ground, outline=[(0, 0.5), (1, 0.5)])
for rule in (lk.JointRange(joint=2, range=lk.AngleRange()), lk.JointRegion(),
             lk.PointRegion(outline=[(0, 0), (1, 1)]),
             lk.PointRegion(point=lk.Point.CrankPin, outline=rectangle(0, 0, 1, 1)),
             lk.PointSide(start=lk.Point.Tool, end=lk.Point.Tool), lk.Clearance(a=bar, b=bar),
             lk.Clearance(a=pin, b=wall),
             lk.Conditioning(), lk.HoldingTorque(),
             lk.JointRange(range=lk.AngleRange()),
             lk.JointRange(range=lk.AngleRange(min=100, max=175)),
             lk.JointRegion(outline=rectangle(-60, 60, 30, 120)),
             lk.PointRegion(outline=[(0, 0), (2, 0), (0, 1), (1, 1)]),
             lk.PointSide(start=lk.Point.KneeA, end=lk.Point.Joint, point=lk.Point.Tool)):
    bad = with_rule(rule)
    check(bad.problem == "?" and not bad.is_valid() and bad.check(home).reason == Reason.Invalid and
          not bad.check_move(home, home).ok(), f"refused: {rule}")
check(raises(TypeError, lambda: Space.Limit(name="?", rule=None)), "None is no rule")
check(raises(TypeError, lambda: Space.Limit("?", region)), "keyword arguments only")
check(with_rule(region, keep=-0.01).problem == "?", "keep is not for loosening a limit")
check(with_rule(lk.Clearance(a=pin, b=wall), keep=0.01).is_valid(), "a point to keep off a line")
check(Space(stem, Space.Config(max_step=0.25)).problem == "max_step" and Space.MAX_STEP < 0.25,
      "a step in degrees")
check(box.is_valid() and box.problem == "", "nothing wrong with this one")
check(all(math.isnan(v) for v in box.frame(home, lk.Body.Crank).origin), "a five-bar has no crank")

# --- values --------------------------------------------------------------------------------
again = copy.deepcopy(limits[5])
check(again.name == "bar to bracket" and again.keep == 0.025 and
      again.rule.b.outline == bracket.outline, "a limit copies with its rule")
config = full.config
check(len(config.limits) == len(limits) and config.center is None and
      near(config.max_step, math.radians(0.25), 1e-9), "a workspace gives its config back")
config.center = (0.5, 2.5)
check(config.center == (0.5, 2.5) and full.config.center is None, "as a copy")
# a limit that is changed where that would do nothing says so
kept = config.limits
limit, rule = kept[0], kept[5].rule
for what, change in (("limits.append", lambda: kept.append(limit)),
                     ("limit.keep", lambda: setattr(limit, "keep", 1.0)),
                     ("limit.rule", lambda: setattr(limit, "rule", region)),
                     ("rule.a", lambda: setattr(rule, "a", bracket)),
                     ("part.radius", lambda: setattr(rule.a, "radius", 0.1)),
                     ("outline.append", lambda: rule.a.outline.append((0, 0))),
                     ("region.keep_out", lambda: setattr(region, "keep_out", True))):
    check(raises(AttributeError, change), f"{what} cannot be changed")
# and what was read stays good when the config gets other limits
for count in range(50):
    config.limits = [kept[count % len(kept)]] * (count % 7)
config.limits = list(kept) + [Space.Limit(name="one more", rule=region)]
check(len(config.limits) == len(limits) + 1 and [one.name for one in kept] == [
    one.name for one in limits] and rule.a.outline == bar.outline and limit.keep == 0,
      "the limits read before are what they were")
for text, value in (("Limit(name='box'", box.config.limits[0]),
                    ("Check(ok=False, reason=Reason.Limit", answer),
                    ("Move(ok=True, reason=Reason.Returning", partway), ("Part(2 corners", bar),
                    ("Frame(origin", ground), ("Config(1 limit,", box.config),
                    ("Workspace(1 limit, valid)", box), ("not valid: ?", with_rule(lk.JointRegion()))):
    check(text in repr(value), f"repr: {value!r}")
for cls in (Space, espp.FiveBarWorkspacef, espp.FourBarWorkspace, espp.FourBarWorkspacef):
    check(not cls.Check().ok() and cls.Check().reason == Reason.Invalid and
          not cls.Move().ok() and not cls.Move().inside,
          f"{cls.__name__}: an answer nobody gave is a refusal")
wrap = lk.AngleRange(min=2.5, max=3.8)
check(near(wrap.depth(-3.0), 3.8 - (2 * math.pi - 3.0), 1e-12) and wrap.depth(2.4) < 0,
      "AngleRange.depth() across +-pi")

print("workspace_test:", "PASS" if failures == 0 else f"{failures} FAILED")
sys.exit(1 if failures else 0)
