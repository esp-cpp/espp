"""Test of the planar math and drive kinematics bindings.

Checks that the C++ results come through python unchanged: the angle helpers,
Pose2d / Pose2f (compose, inverse, between, transform, exp / log round trips,
moving along an arc), Twist2d / Twist2f64 arithmetic, the differential-drive
and omni-drive kinematics (inverse then forward gives the velocity back,
desaturation keeps the curvature), and the odometry (a constant-curvature arc
in any number of steps lands on the same circle; the motor-angle odometry
ignores the first update and resyncs). Also copies and reprs.

Exit code 0 on full pass, 1 on any failure.
"""

import copy
import math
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


# --- angles -------------------------------------------------------------------
check(near(espp.wrap_angle(3 * math.pi / 2), -math.pi / 2, 1e-12), "wrap_angle")
check(near(espp.wrap_angle_positive(-math.pi / 2), 3 * math.pi / 2, 1e-12), "wrap_angle_positive")
check(espp.wrap_angle_positive(2 * math.pi) < 2 * math.pi, "wrap_angle_positive < 2 pi")
check(near(espp.angle_difference(math.radians(170), math.radians(-170)), math.radians(20), 1e-12),
      "angle_difference across +-pi")
check(near(espp.unwrap_angle(0.1, 4 * math.pi), 4 * math.pi + 0.1, 1e-12), "unwrap_angle")

# --- twists -------------------------------------------------------------------
t = espp.Twist2d(vx=1.0, vy=-2.0, wz=0.5)
check((t.vx, t.vy, t.wz) == (1.0, -2.0, 0.5), "Twist2d fields")
check(t * 2 == espp.Twist2d(2, -4, 1), "Twist2d * scalar")
check(2 * t == t * 2, "scalar * Twist2d")
check(t + t - t == t, "Twist2d + / -")
check(-t == espp.Twist2d(-1, 2, -0.5), "-Twist2d")
check(t.is_finite() and not espp.Twist2d(math.nan).is_finite(), "Twist2d.is_finite")
check(espp.Twist2f64(0.1, 0, 0).is_near(espp.Twist2f64(0.1 + 1e-12, 0, 0), 1e-9),
      "Twist2f64.is_near")
check(repr(t) == "Twist2d(vx=1, vy=-2, wz=0.5)", f"Twist2d repr: {t!r}")
c = copy.copy(t)
c.vx = 5
check(t.vx == 1.0, "copy.copy(Twist2d) is a copy")

# --- poses --------------------------------------------------------------------
a = espp.Pose2d(1.0, 2.0, math.pi / 2)
b = espp.Pose2d(0.5, 0.0, 0.25)
ab = a * b
check(ab == a.compose(b), "Pose2d * is compose")
check(ab.is_near(espp.Pose2d(1.0, 2.5, math.pi / 2 + 0.25), 1e-12, 1e-12), "compose")
check((a * a.inverse()).is_near(espp.Pose2d.identity(), 1e-12, 1e-12), "inverse")
check((a * a.between(b)).is_near(b, 1e-12, 1e-12), "between")
x, y = a.transform((1.0, 0.0))
check(near(x, 1.0, 1e-12) and near(y, 3.0, 1e-12), f"transform: {(x, y)}")
x, y = a.rotate((1.0, 0.0))
check(near(x, 0.0, 1e-12) and near(y, 1.0, 1e-12), f"rotate: {(x, y)}")
check(a.translation() == (1.0, 2.0), "translation")
check(espp.Pose2d.from_translation((1.0, 2.0), 3 * math.pi).is_near(
    espp.Pose2d(1, 2, math.pi), 1e-12, 1e-12), "from_translation wraps the yaw")
check(near(espp.Pose2d(0, 0, 7.0).wrapped().yaw, espp.wrap_angle(7.0), 1e-15), "wrapped")
for d in (espp.Twist2f64(1.0, 0.2, 0.7), espp.Twist2f64(0.3, -0.1, 0.0),
          espp.Twist2f64(0.0, 0.0, -2.5)):
    check(espp.Pose2d.exp(d).log().is_near(d, 1e-12), f"exp then log: {d!r}")
# a quarter circle of radius 1: forward 1 unit of time at 1 m/s, pi/2 rad/s
q = espp.Pose2d.exp(espp.Twist2f64(math.pi / 2, 0, math.pi / 2))
check(q.is_near(espp.Pose2d(1, 1, math.pi / 2), 1e-12, 1e-12), f"exp along an arc: {q!r}")
check(espp.Pose2d().moved_by(espp.Twist2f64(math.pi / 2, 0, math.pi / 2)) == q, "moved_by")
check(repr(espp.Pose2d(1, 2, 0.5)) == "Pose2d(x=1, y=2, yaw=0.5)", "Pose2d repr")
pf = espp.Pose2f(1.0, 2.0, 0.5)
check(isinstance(pf * pf, espp.Pose2f), "Pose2f compose")
check(copy.deepcopy(a) == a, "deepcopy(Pose2d)")

# --- differential drive -------------------------------------------------------
K = espp.DiffDriveKinematics
config = K.Config(wheel_radius=0.1, track_width=0.5, gear_ratio=10, invert_left=True)
kin = K(config)
check(kin.is_valid(), "DiffDriveKinematics.is_valid")
check(not K(K.Config()).is_valid(), "default geometry is invalid")
v = espp.Twist2d(1.0, 0.0, 2.0)
m = kin.motor_speeds(v)
# wheels: left (1 - 0.5) / 0.1 = 5, right (1 + 0.5) / 0.1 = 15 rad/s; x10 gear; left inverted
check(near(m.left, -50, 1e-4) and near(m.right, 150, 1e-4), f"motor_speeds: {m!r}")
back = kin.twist(m)
check(back.is_near(v, 1e-5), f"twist(motor_speeds(v)) == v: {back!r}")
limited = K(K.Config(wheel_radius=0.1, track_width=0.5, max_motor_speed=10)).motor_speeds(v)
check(near(max(abs(limited.left), abs(limited.right)), 10, 1e-5), "max_motor_speed")
check(near(limited.right / limited.left, 3.0, 1e-5), "desaturation keeps the curvature")
d = kin.displacement(-2 * math.pi * 10, 2 * math.pi * 10)  # each wheel one turn
check(near(d.vx, 2 * math.pi * 0.1, 1e-6) and near(d.wz, 0, 1e-6), f"displacement: {d!r}")
s = K.desaturate(K.MotorSpeeds(20, -40), 10)
check(s == K.MotorSpeeds(5, -10), f"desaturate: {s!r}")

# --- omni drive ---------------------------------------------------------------
# three wheels at 120 degrees, rolling tangentially, radius 0.2 m from the centre
O3 = espp.OmniDriveKinematics3
wheels = []
for i in range(3):
    th = 2 * math.pi * i / 3
    wheels.append(O3.Wheel(x=0.2 * math.cos(th), y=0.2 * math.sin(th),
                           roll_direction=th + math.pi / 2, radius=0.03))
omni = O3(O3.Config(wheels))
check(omni.is_valid() and omni.is_full_rank(), "3-wheel omni is valid and full rank")
v = espp.Twist2d(0.3, -0.2, 1.0)
speeds = omni.motor_speeds(v)
check(len(speeds) == 3, "three motor speeds")
est = omni.estimate(speeds)
check(est.twist.is_near(v, 1e-4) and est.residual < 1e-4, f"omni round trip: {est.twist!r}")
check(omni.twist(speeds).is_near(v, 1e-4), "omni twist")
O4 = espp.OmniDriveKinematics4
w4 = [O4.Wheel(x=0, y=0, roll_direction=0, radius=0.05)] * 4  # all on one spot, one way
check(not O4(O4.Config(w4)).is_full_rank(), "degenerate 4-wheel layout is not full rank")

# --- odometry -----------------------------------------------------------------
# the same steady arc in 10 or 1000 steps lands on the same pose (exact arcs)
arc = espp.Twist2d(0.5, 0.0, 0.8)
end = []
for n in (10, 1000):
    o = espp.PlanarOdometry()
    for _ in range(n):
        o.integrate(arc, 2.0 / n)
    end.append(o.pose())
check(end[0].is_near(end[1], 1e-6, 1e-6), f"step-size independent: {end}")
check(end[1].is_near(espp.Pose2d.exp(espp.Twist2f64(1.0, 0.0, 1.6)), 1e-6, 1e-6),
      "integrate == exp(velocity * time)")
o = espp.PlanarOdometry(espp.Pose2d(1, 1, 7.0))
check(near(o.pose().yaw, espp.wrap_angle(7.0), 1e-12), "PlanarOdometry start yaw wrapped")
o.reset()
check(o.pose() == espp.Pose2d(), "PlanarOdometry.reset")
o.move_by(espp.Twist2d(1, 0, 0))
o.move_by(espp.Twist2f64(1, 0, 0))
check(o.pose().is_near(espp.Pose2d(2, 0, 0), 1e-12, 1e-12), "move_by float and double")
before = o.pose()
o.move_by(espp.Twist2d(math.nan, 0, 0))
check(o.pose() == before, "a displacement that is not finite is ignored")

D = espp.DiffDriveOdometry
od = D(D.Config(K.Config(wheel_radius=0.1, track_width=0.5), max_step_angle=100))
check(od.update(1000.0, 1000.0) == espp.Pose2d(), "first update only records the angles")
p = od.update(1010.0, 1010.0)  # both wheels 10 rad: 1 m straight
check(p.is_near(espp.Pose2d(1, 0, 0), 1e-9, 1e-9), f"update: {p!r}")
od.update(5000.0, 5000.0)  # a jump bigger than max_step_angle: a resync, not motion
check(od.pose().is_near(espp.Pose2d(1, 0, 0), 1e-9, 1e-9), "max_step_angle")
od.resync()
od.update(0.0, 0.0)
check(od.pose().is_near(espp.Pose2d(1, 0, 0), 1e-9, 1e-9), "resync")
check(od.velocity(K.MotorSpeeds(10, 10)).is_near(espp.Twist2d(1, 0, 0), 1e-6), "velocity")
check(od.kinematics().config().track_width == 0.5, "kinematics()")
check(D(K.Config(wheel_radius=0.1, track_width=0.5)).pose() == espp.Pose2d(),
      "DiffDriveOdometry from a kinematics config")

if failures:
    print(f"{failures} failure(s)")
    sys.exit(1)
print("planar_test: all checks passed")
