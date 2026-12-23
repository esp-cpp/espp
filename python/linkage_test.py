"""Test of the linkage bindings: FiveBar / FiveBarf and JointMap / JointMapf.

Checks the C++ results through python: every golden pose in
components/linkage/test/golden_poses.json (the poses every implementation of
the solvers checks against) solves both ways in double and in float; the
assemblies inverse_all() lists and their labels, a pose in another assembly
refused by forward(), out-of-reach targets, the knee stops (inverse() refuses,
forward() still returns), the Jacobian against finite differences, the joint
torques by virtual work, the singularity measures, an invalid geometry, and
JointMap's motor <-> link round trips and unwrapping. Also keyword-only
configs, copies and reprs.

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


def near_point(a, b, tol):
    return math.hypot(a[0] - b[0], a[1] - b[1]) <= tol


def near_angle(a, b, tol):
    return abs(espp.angle_difference(a, b)) <= tol


def raises(exception, call):
    """Whether call() raises the exception."""
    try:
        call()
    except exception:
        return True
    return False


Bend = espp.linkage.Bend
Side = espp.linkage.Side
GOLDEN = pathlib.Path(__file__).resolve().parent.parent / "components/linkage/test/golden_poses.json"


def config_from(cls, c):
    """A FiveBar(f).Config from a golden file's config."""
    return cls.Config(pivot_a=tuple(c["pivot_a"]), pivot_b=tuple(c["pivot_b"]),
                      proximal_a=c["proximal_a"], distal_a=c["distal_a"],
                      proximal_b=c["proximal_b"], distal_b=c["distal_b"], tool=tuple(c["tool"]),
                      bend_a=Bend.Ccw if c["bend_a"] == "ccw" else Bend.Cw,
                      bend_b=Bend.Ccw if c["bend_b"] == "ccw" else Bend.Cw,
                      closure=Side.Left if c["closure"] == "left" else Side.Right)


# --- golden poses, both ways, in double and in float -------------------------------
golden = json.loads(GOLDEN.read_text())
check(golden["format"] == "espp.linkage.golden/1", "golden file format")
checked = 0
for linkage in golden["linkages"]:
    if linkage["type"] != "five_bar":
        continue
    length_tol = linkage["tolerance"]["length"]
    angle_tol = linkage["tolerance"]["angle"]
    for cls, round_trip in ((espp.FiveBar, 1e-9), (espp.FiveBarf, 1e-5)):
        five = cls(config_from(cls, linkage["config"]))
        tag = f"{cls.__name__} {linkage['name']}"
        check(five.is_valid(), f"{tag}: valid")
        for pose in linkage["poses"]:
            where = f"{tag} {pose['name']}"
            fk = five.forward(tuple(pose["q"]))
            check(fk is not None, f"{where}: forward() solves")
            if fk is not None:
                for point in ("tool", "knee_a", "knee_b", "joint"):
                    if point in pose:
                        check(near_point(getattr(fk, point), pose[point], length_tol),
                              f"{where}: forward() {point} {getattr(fk, point)} vs {pose[point]}")
            ik = five.inverse(tuple(pose["tool"]))
            check(ik is not None, f"{where}: inverse() solves")
            if ik is not None:
                check(all(near_angle(a, b, angle_tol) for a, b in zip(ik.q, pose["q"])),
                      f"{where}: inverse() q {ik.q} vs {pose['q']}")
                back = five.forward(ik.q)
                check(back is not None and near_point(back.tool, ik.tool, round_trip) and
                      near_point(back.joint, ik.joint, round_trip),
                      f"{where}: forward(inverse(p)) is inverse(p)")
            checked += 1
check(checked >= 12, f"checked {checked} golden poses")

# --- the STEM seat: assemblies and labels ------------------------------------------
stem_cfg = config_from(espp.FiveBar, golden["linkages"][0]["config"])
stem = espp.FiveBar(stem_cfg)
home = (0.066, 0.2085)
everything = stem.inverse_all(home)
check(len(everything) == 4, f"four assemblies reach home: {everything}")
check(len({(s.bend_a, s.bend_b) for s in everything}) == 4, "one per pair of knee bends")
configured = [s for s in everything if s.configured]
check(len(configured) == 1, "exactly one is the configured assembly")
check(everything[0].configured, "the configured assembly is listed first")
check(configured and configured[0].bend_a == Bend.Ccw and configured[0].bend_b == Bend.Cw and
      configured[0].closure == Side.Right, "the configured one carries the configured labels")
check(configured and configured[0].pose.q == stem.inverse(home).q,
      "inverse() is the configured one of inverse_all()")
check(all(stem.matches(s.pose) == s.configured for s in everything),
      "matches() the poses of the assembly it is built in")
for s in everything:
    check(near_point(s.pose.tool, home, 1e-12), f"every assembly puts the tool at home: {s}")
    # a linkage built in that assembly reproduces it from its joint angles
    built = copy.copy(stem_cfg)
    built.bend_a, built.bend_b, built.closure = s.bend_a, s.bend_b, s.closure
    other = espp.FiveBar(built).forward(s.pose.q)
    check(other is not None and near_point(other.joint, s.pose.joint, 1e-9),
          f"forward() in the solution's own assembly reproduces it: {s}")
    # the configured linkage refuses angles that close only with a knee bent the other way
    if not s.configured and s.closure == stem_cfg.closure:
        check(stem.forward(s.pose.q) is None,
              f"forward() refuses a pose in another assembly: {s}")
check(stem.inverse((1.0, 1.0)) is None and stem.inverse_all((1.0, 1.0)) == [],
      "out of reach: no pose")
check(stem.inverse((math.nan, 0.0)) is None and stem.forward((math.inf, 0.0)) is None,
      "not finite: no pose")

# --- knee stops ----------------------------------------------------------------------
pose = stem.inverse(home)
stopped_cfg = copy.copy(stem_cfg)
stopped_cfg.knee_a = espp.linkage.AngleRange(min=pose.knee_angle_a + 0.1,
                                              max=pose.knee_angle_a + 0.5)
stopped = espp.FiveBar(stopped_cfg)
check(stopped.inverse(home) is None, "inverse() refuses a pose past a knee stop")
pressed = stopped.forward(pose.q)
check(pressed is not None and not stopped.within_knee_ranges(pressed),
      "forward() still returns it, and within_knee_ranges() tells")
check(all(not s.within_knee_ranges for s in stopped.inverse_all(home) if s.configured),
      "inverse_all() labels it outside the knee ranges")
check(stem.within_knee_ranges(pose), "no stops: every pose is within the knee ranges")

# --- Jacobian, torques, singularity ------------------------------------------------
q = pose.q
j = stem.jacobian(q)
h = 1e-6
for col in range(2):
    dq = [0.0, 0.0]
    dq[col] = h
    plus = stem.forward((q[0] + dq[0], q[1] + dq[1])).tool
    minus = stem.forward((q[0] - dq[0], q[1] - dq[1])).tool
    for row in range(2):
        numeric = (plus[row] - minus[row]) / (2 * h)
        check(near(j[row][col], numeric, 1e-6),
              f"jacobian[{row}][{col}] {j[row][col]} vs finite difference {numeric}")
force = (3.0, 9.81 * 20)  # push forward and hold 20 kg
tau = stem.joint_torques(q, force)
check(tau is not None and
      near(tau[0], j[0][0] * force[0] + j[1][0] * force[1], 1e-9) and
      near(tau[1], j[0][1] * force[0] + j[1][1] * force[1], 1e-9), "joint_torques = J^T F")
# virtual work: the motors' work over a small move equals the tool's
dq = (1e-6, -2e-6)
moved = stem.forward((q[0] + dq[0], q[1] + dq[1])).tool
tool_work = force[0] * (moved[0] - pose.tool[0]) + force[1] * (moved[1] - pose.tool[1])
check(near(tau[0] * dq[0] + tau[1] * dq[1], tool_work, 1e-9), "virtual work balances")
check(stem.joint_torques(q, (math.nan, 0.0)) is None, "a non-finite force: no torques")
sing = stem.singularity(q)
check(sing is not None and all(0 < v <= 1 for v in (sing.serial_a, sing.serial_b, sing.parallel))
      and sing.condition >= 1 and not sing.is_singular(0.1), f"home is far from singular: {sing}")
check(sing.is_singular(1.0), "everything is within a tolerance of 1")
check(stem.jacobian((0.0, 0.0)) is None and stem.singularity((0.0, 0.0)) is None and
      stem.inverse_jacobian((0.0, 0.0)) is None, "no pose: no Jacobian, no singularity")
# the inverse Jacobian: the joint speeds for a tool velocity
k = stem.inverse_jacobian(q)
check(k is not None and all(
    near(sum(k[r][i] * j[i][col] for i in range(2)), float(r == col), 1e-9)
    for r in range(2) for col in range(2)), "inverse_jacobian() inverts jacobian()")
# a pose in place of joint angles
at_q = stem.forward(q)
check(stem.jacobian(at_q) == j and stem.inverse_jacobian(at_q) == k and
      stem.joint_torques(at_q, force) == tau and
      stem.singularity(at_q).condition == sing.condition, "queries take a pose as well")
# on a knee stop is inside it; past it, only within a margin
at_stop = copy.copy(stem_cfg)
at_stop.knee_a = espp.linkage.AngleRange(min=pose.knee_angle_a, max=pose.knee_angle_a + 1.0)
check(espp.FiveBar(at_stop).within_knee_ranges(stem.forward(q)), "on a stop is inside it")
at_stop.knee_a = espp.linkage.AngleRange(min=pose.knee_angle_a + 0.01, max=pose.knee_angle_a + 1.0)
past = espp.FiveBar(at_stop)
check(not past.within_knee_ranges(pose) and past.within_knee_ranges(pose, margin=0.02),
      "within_knee_ranges() takes a margin")

# --- float matches double to its rounding -------------------------------------------
stem_f = espp.FiveBarf(config_from(espp.FiveBarf, golden["linkages"][0]["config"]))
pose_f = stem_f.inverse(home)
check(pose_f is not None and all(near(a, b, 1e-5) for a, b in zip(pose_f.q, pose.q)),
      f"float inverse() agrees with double: {pose_f} vs {pose}")

# --- an invalid geometry ----------------------------------------------------------------
bad = espp.FiveBar(espp.FiveBar.Config())
check(not bad.is_valid(), "a default config is not valid")
check(bad.forward((0.0, 0.0)) is None and bad.inverse((0.0, 0.0)) is None and
      bad.inverse_all((0.0, 0.0)) == [] and bad.singularity((0.0, 0.0)) is None,
      "an invalid linkage solves nothing")
check(not espp.FiveBar(espp.FiveBar.Config(
    pivot_b=(10.0, 0.0), proximal_a=1.0, distal_a=1.0, proximal_b=1.0, distal_b=1.0)).is_valid(),
    "pivots too far apart for the arms to meet")
check(not espp.linkage.AngleRange(min=1.0, max=0.0).is_valid(), "min > max is invalid")

# --- AngleRange across +-pi ------------------------------------------------------------
wrap = espp.linkage.AngleRange(min=2.5, max=3.8)
check(wrap.contains(-3.0) and wrap.contains(3.0 + 4 * math.pi) and not wrap.contains(0.0),
      "AngleRange works across +-pi and by whole turns")
check(not wrap.contains(2.4) and wrap.contains(2.4, margin=0.2) and wrap.contains(2.5),
      "AngleRange.contains() takes a margin; its ends are inside")
check(espp.linkage.AngleRange().contains(1234.5), "the default range is a whole turn")
check(espp.linkage.AngleRangef(min=-0.5, max=0.5).contains(0.25), "AngleRangef")

# --- the four-bar: golden poses, from_points, travel ------------------------------------
Link = espp.linkage.Link
UP = (0.0, 1.0)
for entry in golden["linkages"]:
    if entry["type"] != "four_bar":
        continue
    c = entry["config"]
    length_tol, angle_tol = entry["tolerance"]["length"], entry["tolerance"]["angle"]
    for cls, limits in ((espp.FourBar, espp.linkage.AngleRange),
                        (espp.FourBarf, espp.linkage.AngleRangef)):
        four = cls(cls.Config(
            pivot_a=tuple(c["pivot_a"]), pivot_b=tuple(c["pivot_b"]), crank=c["crank"],
            coupler=c["coupler"], rocker=c["rocker"],
            closure=Side.Left if c["closure"] == "left" else Side.Right,
            tool_link=Link.Rocker if c["tool_link"] == "rocker" else Link.Coupler,
            tool=tuple(c["tool"]), parallel_offset=tuple(c["parallel_offset"]),
            travel=limits(min=c["travel"][0], max=c["travel"][1])))
        check(four.is_valid(), f"{cls.__name__} {entry['name']}: valid")
        for g in entry["poses"]:
            where = f"{cls.__name__} {entry['name']} {g['name']}"
            fk = four.forward(g["q"])
            check(fk is not None and all(near_point(getattr(fk, point), g[point], length_tol)
                                         for point in ("tool", "crank_pin", "joint")),
                  f"{where}: forward() {fk}")
            ik = four.inverse(UP, g["tool"][1])
            check(ik is not None and near_angle(ik.q, g["q"], angle_tol),
                  f"{where}: inverse() {ik} vs {g['q']}")
            checked += 1
check(checked >= 22, f"checked {checked} golden poses in all")

corner = espp.FourBar(espp.FourBar.Config.from_points(
    pivot_a=(-0.325, 0.1607), pivot_b=(-0.235, 0.1107), crank_pin=(-0.3547, 0.2457),
    joint=(-0.2604, 0.2788), tool_pin=(-0.3935, 0.1565), tool=(-0.4834, 0.1061)))
cad = math.atan2(0.2457 - 0.1607, -0.3547 + 0.325)
at_cad = corner.forward(cad)
check(near_point(at_cad.tool, (-0.4834, 0.1061), 1e-12), "from_points() reproduces its pose")
h = 1e-6
numeric = [(b - a) / (2 * h) for a, b in zip(corner.forward(cad - h).tool,
                                             corner.forward(cad + h).tool)]
j = corner.jacobian(at_cad)
check(near_point(j, numeric, 1e-6) and corner.jacobian(cad) == j, "FourBar.jacobian()")
check(near(corner.joint_torque(at_cad, (10.0, 500.0)), 10 * j[0] + 500 * j[1], 1e-9) and
      corner.joint_torque(cad, (10.0, 500.0)) == corner.joint_torque(at_cad, (10.0, 500.0)),
      "FourBar.joint_torque()")
sing = corner.singularity(at_cad)
check(0 < sing.transmission <= 1 and 0 < sing.toggle <= 1 and not sing.is_singular(0.1) and
      corner.singularity(cad).toggle == sing.toggle, f"FourBar.singularity(): {sing}")
twice = corner.inverse_all(UP, 0.15)
check(len(twice) == 2 and corner.inverse(UP, 0.15) is None,
      "all the way round, the wheel passes 0.15 m twice")
check(all(near(p.tool[1], 0.15, 1e-9) for p in twice), "every one is at that height")
c = corner.config()
c.travel = espp.linkage.AngleRange(min=1.2, max=4.5)
check(espp.FourBar(c).inverse(UP, 0.15) is not None, "in its travel, once")
check(not espp.FourBar(c).within_travel(corner.forward(1.15)) and
      espp.FourBar(c).within_travel(corner.forward(1.15), margin=0.1), "within_travel()'s margin")
check(corner.forward(0.0) is None and corner.jacobian(math.nan) is None and
      corner.inverse((0.0, 0.0), 0.1) is None and
      not espp.FourBar(espp.FourBar.Config()).is_valid(), "no pose: None")
check(raises(TypeError, lambda: espp.FourBar.Config((0.0, 0.0))), "FourBar.Config is keyword-only")
check(repr(at_cad).startswith("FourBar.Pose(q=") and "Link.Rocker" in repr(c), "FourBar reprs")
check(copy.deepcopy(c).travel.max == 4.5, "deepcopy keeps travel")

# --- a parallelogram, past the line where its links line up ------------------------------
para = espp.FourBar(espp.FourBar.Config.parallelogram(pivot_a=(0.0, 0.0), pivot_b=(0.1, 0.0),
                                                      arm=0.2, tool=(0.03, -0.05)))
check(para.config().opposite_links_equal() and not c.opposite_links_equal(),
      "opposite_links_equal()")
for angle in (170, 60, 5, 0, -5, -60, -170):
    p = para.forward(math.radians(angle))
    check(near_angle(p.rocker_angle, math.radians(angle), 1e-12) and
          near_angle(p.coupler_angle, 0.0, 1e-12) and
          near_point(p.tool, (p.crank_pin[0] + 0.13, p.crank_pin[1] - 0.05), 1e-12),
          f"parallelogram at {angle} deg: {p}")
    check(near_point(para.jacobian(p), (-0.2 * math.sin(math.radians(angle)),
                                        0.2 * math.cos(math.radians(angle))), 1e-12),
          f"parallelogram jacobian at {angle} deg")
    check(any(near_angle(s.q, math.radians(angle), 1e-6) for s in para.inverse_all(UP, p.tool[1])),
          f"parallelogram inverse at {angle} deg")

# --- JointMap ------------------------------------------------------------------------------
jm = espp.JointMap(offset=0.3, gear=9.0, invert=True, wrap_center=3.0, min=2.0, max=4.0)
check(jm.is_valid(), "JointMap valid")
for motor in (-20.0, 0.0, 1.0, 7.5):
    link = jm.to_link(motor)
    check(near(link, 0.3 - motor / 9.0, 1e-12), f"to_link({motor}) is inverted and geared")
check(near(jm.unwrap(-3.0), 2 * math.pi - 3.0, 1e-12), "unwrap() takes -3 within pi of 3")
check(jm.contains(-3.0) and not jm.contains(0.0), "contains() unwraps first")
link = jm.unwrap(3.5)
check(near(jm.to_link(jm.to_motor(link)), link, 1e-12), "to_link(to_motor(l)) == l in travel")
check(near(jm.to_motor(3.5 - 2 * math.pi), jm.to_motor(3.5), 1e-9),
      "to_motor() is the same for a whole turn more or less")
check(not espp.JointMap(gear=0.0).is_valid(), "gear 0 is invalid")
check(not espp.JointMap(wrap_center=0.0, min=-4.0).is_valid(), "min below wrap_center - pi")
check(near(jm.to_motor_velocity(2.0), -18.0, 1e-12) and
      near(jm.to_link_velocity(-18.0), 2.0, 1e-12), "speeds are geared and inverted")
check(near(jm.to_motor_torque(18.0), -2.0, 1e-12) and
      near(jm.to_link_torque(-2.0), 18.0, 1e-12), "torques are geared the other way")
check(not jm.contains(4.1) and jm.contains(4.1, margin=0.2), "contains() takes a margin")
jf = espp.JointMapf(gear=2.0)
check(near(jf.to_motor(0.5), 1.0, 1e-6), "JointMapf")

# --- keyword-only configs, copies and reprs ------------------------------------------
check(raises(TypeError, lambda: espp.FiveBar.Config((0.0, 0.0))), "Config is keyword-only")
check(raises(TypeError, lambda: espp.JointMap(0.0, 1.0)), "JointMap is keyword-only")
check(raises(TypeError, lambda: espp.linkage.AngleRange(0.0, 1.0)), "AngleRange is keyword-only")
c = copy.copy(stem_cfg)
c.proximal_a = 1.0
check(stem_cfg.proximal_a == 0.31, "copy.copy(Config) is a copy")
d = copy.deepcopy(stopped_cfg)
check(d.knee_a is not None and d.knee_a.min == stopped_cfg.knee_a.min, "deepcopy keeps knee_a")
check(stem.config().pivot_b == (0.17, 0.0), "config() returns the configuration")
check(repr(stem_cfg).startswith("FiveBar.Config(pivot_a=(0, 0), pivot_b=(0.17, 0)"),
      f"Config repr: {stem_cfg!r}")
check(repr(pose).startswith("FiveBar.Pose(q=("), "Pose repr")
check("configured=True" in repr(configured[0]), "Solution repr")
check(repr(jm).startswith("JointMap(offset=0.3, gear=9, invert=True"), f"JointMap repr: {jm!r}")
check(repr(espp.linkage.AngleRange(min=-1, max=1)) == "linkage.AngleRange(min=-1, max=1)",
      "AngleRange repr")

if failures:
    print(f"{failures} failure(s)")
    sys.exit(1)
print("linkage_test: all checks passed")
