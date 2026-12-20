"""Test of the 3D math bindings: Vector3d, Quaternion and their helpers.

Checks, for the float and double specializations, that the C++ results come
through python unchanged: the vector operations, rotations from axis-angle and
Euler angles (ROS conventions: active, Z-Y-X), the round trips back, the
swing-twist split, the index (bounds-checked, negative from the end), copies,
scalar * vector, and the reprs.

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


def raises(exc, fn):
    """Whether calling fn raises exc."""
    try:
        fn()
    except exc:
        return True
    return False


for suffix, tol in (("double", 1e-12), ("float", 1e-5)):
    V = getattr(espp, f"Vector3d_{suffix}")
    Q = getattr(espp, f"Quaternion_{suffix}")
    E = getattr(espp, f"EulerAngles_{suffix}")
    name = f"[{suffix}]"

    # vectors
    a, b = V(1, 2, 3), V(-2, 0.5, 4)
    check(V() == V.zero(), f"{name} default is zero")
    check(near(a.dot(b), 11.0, tol), f"{name} dot")
    c = V.unit_x().cross(V.unit_y())
    check(c == V.unit_z(), f"{name} x cross y is z")
    check(near(V(3, 4, 0).magnitude(), 5.0, tol), f"{name} magnitude")
    check(near(V(1, 0, 0).angle(V(0, 1, 0)), math.pi / 2, tol), f"{name} angle")
    s = a + b
    check(near(s.x(), -1.0, tol) and near(s.z(), 7.0, tol), f"{name} +")
    check(near((a * 2.0).y(), 4.0, tol), f"{name} * scalar")
    check([a[0], a[1], a[2]] == list(a.to_array()), f"{name} index and to_array")
    check(raises(IndexError, lambda: a[3]), f"{name} index 3 raises IndexError")
    check(list(a) == [a.x(), a.y(), a.z()], f"{name} iterates over x, y, z")
    check(len(a) == 3 and a[-1] == a.z(), f"{name} len and negative index")
    check(raises(IndexError, lambda: a[-4]), f"{name} index -4 raises IndexError")
    w = V(1, 2, 3)
    w[1] = 5
    check(w.y() == 5, f"{name} __setitem__")
    check((2.0 * a).is_near(a * 2.0, tol), f"{name} scalar * vector")
    c1 = copy.copy(a)
    c2 = copy.deepcopy(a)
    c3 = V(a)
    c1 += V(1, 1, 1)
    check(a == V(1, 2, 3) and c2 == a and c3 == a, f"{name} copies are separate")
    check(repr(V(1, 2, 3)) == f"Vector3d_{suffix}(1, 2, 3)", f"{name} vector repr: {V(1, 2, 3)!r}")

    # rotations: a quarter turn about z takes x to y (active, right-handed)
    q = Q.from_axis_angle(V.unit_z(), math.pi / 2)
    r = q.rotate(V.unit_x())
    check(r.is_near(V.unit_y(), tol), f"{name} quarter turn about z takes x to y")
    check((q * V.unit_x()).is_near(V.unit_y(), tol), f"{name} q * v rotates v")
    check(near(q.norm(), 1.0, tol), f"{name} unit")

    # Euler angles: from_euler(roll, pitch, yaw) == yaw about z * pitch about y * roll about x
    roll, pitch, yaw = 0.3, -0.4, 1.2
    qe = Q.from_euler(roll, pitch, yaw)
    composed = (Q.from_axis_angle(V.unit_z(), yaw) * Q.from_axis_angle(V.unit_y(), pitch)
                * Q.from_axis_angle(V.unit_x(), roll))
    check(qe.angle_to(composed) < 10 * tol, f"{name} Z-Y-X composition")
    e = qe.to_euler()
    check(isinstance(e, E), f"{name} to_euler gives EulerAngles_{suffix}")
    check(near(e.roll, roll, 10 * tol) and near(e.pitch, pitch, 10 * tol)
          and near(e.yaw, yaw, 10 * tol), f"{name} Euler round trip: {e!r}")
    check(Q.from_euler(E(roll=roll, pitch=pitch, yaw=yaw)).angle_to(qe) < 10 * tol,
          f"{name} from_euler(EulerAngles)")

    # axis-angle and rotation vectors
    aa = qe.to_axis_angle()
    check(Q.from_axis_angle(aa).angle_to(qe) < 10 * tol, f"{name} from_axis_angle(AxisAngle)")
    check(repr(aa).startswith(f"AxisAngle_{suffix}(axis=Vector3d_{suffix}("), f"{name} {aa!r}")
    qc = copy.copy(qe)
    qc *= q
    check(qe.angle_to(Q.from_euler(roll, pitch, yaw)) < 10 * tol, f"{name} quaternion copy is separate")
    check(near(aa.axis.magnitude(), 1.0, tol), f"{name} unit axis")
    check(Q.from_axis_angle(aa.axis, aa.angle).angle_to(qe) < 10 * tol, f"{name} axis-angle round trip")
    rv = qe.to_rotation_vector()
    check(Q.from_rotation_vector(rv).angle_to(qe) < 10 * tol, f"{name} rotation vector round trip")

    # swing and twist about z: the twist is the heading
    st = qe.swing_twist(V.unit_z())
    check((st.swing * st.twist).angle_to(qe) < 10 * tol, f"{name} swing * twist")
    check(repr(st).startswith(f"SwingTwist_{suffix}(swing=Quaternion_{suffix}("), f"{name} {st!r}")
    check(abs(st.twist.vec().cross(V.unit_z()).magnitude()) < 10 * tol, f"{name} twist about z")

    # the rotation matrix and back
    m = qe.to_rotation_matrix()
    check(Q.from_rotation_matrix(m).angle_to(qe) < 10 * tol, f"{name} rotation matrix round trip")

    # identity, inverse, slerp
    check((qe * qe.inverse()).angle_to(Q.identity()) < 10 * tol, f"{name} inverse")
    half = Q.slerp(Q.identity(), q, 0.5)
    check(near(half.angle_to(Q.identity()), math.pi / 4, 10 * tol), f"{name} slerp halfway")
    check(repr(Q()) == f"Quaternion_{suffix}(1, 0, 0, 0)", f"{name} quaternion repr: {Q()!r}")

if failures:
    print(f"math 3d: {failures} failure(s)")
    sys.exit(1)
print("math 3d: all passed")
