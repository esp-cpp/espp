#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <type_traits>

#include "vector3d.hpp"

namespace espp {
/// @brief Roll, pitch and yaw, in radians (see Quaternion's conventions): about
///        the fixed x, y and z axes, applied to a vector in that order (roll
///        first, yaw last); the same as intrinsic Z-Y-X, yaw first about the
///        body's z.
template <typename T> struct EulerAngles {
  T roll{0};  ///< About x, applied first.
  T pitch{0}; ///< About y.
  T yaw{0};   ///< About z, applied last.
};

/// @brief A rotation as an axis and an angle.
template <typename T> struct AxisAngle {
  Vector3d<T> axis{Vector3d<T>::unit_x()}; ///< Unit axis; unit_x() for the identity.
  T angle{0};                              ///< Radians, in [0, pi].
};

template <typename T> class Quaternion;
template <typename T> struct SwingTwist;

/**
 * @brief A rotation in 3D, as a unit quaternion.
 *
 * Conventions (the ones ROS uses, REP-103):
 * - Hamilton quaternions, stored and constructed as (w, x, y, z), w the scalar part.
 * - The frame is right-handed and a positive angle turns counter-clockwise looking
 *   down the axis (right-hand rule).
 * - Rotations are active: rotate(v) turns the vector v, computing q v q*.
 * - Composition: (a * b).rotate(v) == a.rotate(b.rotate(v)), b applied first. With
 *   frames, if q_ab takes vectors in frame b to frame a, then q_ac = q_ab * q_bc.
 * - Euler angles are roll (about x), pitch (about y) and yaw (about z), applied as
 *   intrinsic Z-Y-X: from_euler(roll, pitch, yaw) == yaw about z * pitch about y * roll about x.
 *
 * The operations that build a rotation return a unit quaternion. Multiplying
 * unit quaternions keeps them (nearly) unit; call normalize() now and then when
 * integrating, as integrated() does.
 *
 * \section quaternion_ex1 Example
 * \snippet math_example.cpp quaternion example
 */
template <typename T> class Quaternion {
  static_assert(std::is_floating_point_v<T>, "Quaternion needs a floating point type");

public:
  using Vector = Vector3d<T>;
  using Euler = EulerAngles<T>;           ///< Roll, pitch and yaw (espp::EulerAngles).
  using AxisAngle = espp::AxisAngle<T>;   ///< An axis and an angle (espp::AxisAngle).
  using SwingTwist = espp::SwingTwist<T>; ///< Swing and twist (espp::SwingTwist).

  /// @brief The identity rotation. Not explicit, so a Quaternion member of a
  ///        designated-initializer Config can be left out, or given as {}.
  constexpr Quaternion() = default;

  /**
   * @brief Constructor from the four parts.
   * @param w The scalar part.
   * @param x The x part of the vector part.
   * @param y The y part of the vector part.
   * @param z The z part of the vector part.
   * @note The values are taken as given, not normalized.
   */
  explicit constexpr Quaternion(T w, T x = 0, T y = 0, T z = 0)
      : w_(w)
      , x_(x)
      , y_(y)
      , z_(z) {}

  /// @brief The identity rotation.
  static constexpr Quaternion identity() { return Quaternion(1, 0, 0, 0); }

  /**
   * @brief A rotation of an angle about an axis.
   * @param axis The axis; need not be unit length. The zero vector gives the identity.
   * @param angle The angle in radians, counter-clockwise looking down the axis.
   * @return The rotation.
   */
  static Quaternion from_axis_angle(const Vector &axis, T angle) {
    Vector u = axis.normalized();
    if (u.magnitude_squared() == T(0)) {
      return identity();
    }
    T s = std::sin(angle / T(2));
    return Quaternion(std::cos(angle / T(2)), u.x() * s, u.y() * s, u.z() * s);
  }

  /// @brief A rotation from an axis and an angle (see from_axis_angle(axis, angle)).
  static Quaternion from_axis_angle(const AxisAngle &aa) {
    return from_axis_angle(aa.axis, aa.angle);
  }

  /**
   * @brief A rotation from a rotation vector: its direction the axis, its length the angle.
   * @param rotation_vector Axis times angle (radians).
   * @return The rotation.
   */
  static Quaternion from_rotation_vector(const Vector &rotation_vector) {
    T angle = rotation_vector.magnitude();
    if (angle < std::numeric_limits<T>::epsilon()) {
      // first order: exp(v/2) ~ (1, v/2)
      return Quaternion(1, rotation_vector.x() / T(2), rotation_vector.y() / T(2),
                        rotation_vector.z() / T(2))
          .normalized();
    }
    return from_axis_angle(rotation_vector / angle, angle);
  }

  /**
   * @brief A rotation from roll, pitch and yaw (intrinsic Z-Y-X, as ROS's tf2 setRPY).
   * @param roll Radians about x.
   * @param pitch Radians about y.
   * @param yaw Radians about z.
   * @return yaw * pitch * roll.
   */
  static Quaternion from_euler(T roll, T pitch, T yaw) {
    T cr = std::cos(roll / T(2)), sr = std::sin(roll / T(2));
    T cp = std::cos(pitch / T(2)), sp = std::sin(pitch / T(2));
    T cy = std::cos(yaw / T(2)), sy = std::sin(yaw / T(2));
    return Quaternion(cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                      cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy);
  }

  /**
   * @brief A rotation from roll, pitch and yaw.
   * @param e The angles.
   * @return yaw * pitch * roll.
   */
  static Quaternion from_euler(const Euler &e) { return from_euler(e.roll, e.pitch, e.yaw); }

  /**
   * @brief The smallest rotation that turns one direction into another.
   * @param from The direction to turn; need not be unit length.
   * @param to The direction to turn it to; need not be unit length.
   * @return The rotation q with q.rotate(from) parallel to \p to. For opposite
   *         directions (to within the type's precision), a half turn about an
   *         axis perpendicular to \p from. The identity if either vector is zero.
   * @note With \p from the measured gravity direction in a body frame (the
   *       accelerometer at rest) and \p to the world's down, this is the body's
   *       tilt: a turn about a horizontal axis, with no twist about the vertical
   *       (its Euler yaw is generally not 0 once it tilts, though).
   */
  static Quaternion from_two_vectors(const Vector &from, const Vector &to) {
    Vector a = from.normalized();
    Vector b = to.normalized();
    if (a.magnitude_squared() == T(0) || b.magnitude_squared() == T(0)) {
      return identity();
    }
    const T d = a.dot(b);
    if (d >= T(0)) {
      // up to a right angle: the half-way quaternion, accurate here
      Vector c = a.cross(b);
      return Quaternion(T(1) + d, c.x(), c.y(), c.z()).normalized();
    }
    // wider: the axis and angle directly. The axis is a x (b's part across a),
    // which is perpendicular to a to the type's precision however nearly
    // opposite the two are, so the rotation still takes a to b.
    const Vector across = b - a * d;
    const T s = across.magnitude(); // sin of the angle
    if (s <= T(4) * std::numeric_limits<T>::epsilon()) {
      // opposite: a half turn about any axis perpendicular to a
      Vector axis = Vector::unit_x().cross(a);
      if (axis.magnitude_squared() < T(0.5)) {
        axis = Vector::unit_y().cross(a);
      }
      return from_axis_angle(axis, std::numbers::pi_v<T>);
    }
    return from_axis_angle(a.cross(across / s), std::atan2(s, d));
  }

  /**
   * @brief A rotation from a rotation matrix (row-major; columns are the rotated axes).
   * @param m A proper rotation matrix.
   * @return The rotation.
   */
  static Quaternion from_rotation_matrix(const std::array<std::array<T, 3>, 3> &m) {
    // Shepperd's method: pivot on the largest of w, x, y, z for accuracy.
    T trace = m[0][0] + m[1][1] + m[2][2];
    Quaternion q;
    if (trace > T(0)) {
      T s = std::sqrt(trace + T(1)) * T(2); // 4w
      q = Quaternion(s / T(4), (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s,
                     (m[1][0] - m[0][1]) / s);
    } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
      T s = std::sqrt(T(1) + m[0][0] - m[1][1] - m[2][2]) * T(2); // 4x
      q = Quaternion((m[2][1] - m[1][2]) / s, s / T(4), (m[0][1] + m[1][0]) / s,
                     (m[0][2] + m[2][0]) / s);
    } else if (m[1][1] > m[2][2]) {
      T s = std::sqrt(T(1) + m[1][1] - m[0][0] - m[2][2]) * T(2); // 4y
      q = Quaternion((m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, s / T(4),
                     (m[1][2] + m[2][1]) / s);
    } else {
      T s = std::sqrt(T(1) + m[2][2] - m[0][0] - m[1][1]) * T(2); // 4z
      q = Quaternion((m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s,
                     s / T(4));
    }
    return q.normalized();
  }

  /// @brief The scalar part.
  constexpr const T &w() const { return w_; }
  /// @brief The x part of the vector part.
  constexpr const T &x() const { return x_; }
  /// @brief The y part of the vector part.
  constexpr const T &y() const { return y_; }
  /// @brief The z part of the vector part.
  constexpr const T &z() const { return z_; }
  /// @brief Set the scalar part.
  constexpr void w(T v) { w_ = v; }
  /// @brief Set the x part of the vector part.
  constexpr void x(T v) { x_ = v; }
  /// @brief Set the y part of the vector part.
  constexpr void y(T v) { y_ = v; }
  /// @brief Set the z part of the vector part.
  constexpr void z(T v) { z_ = v; }

  /// @brief The vector part (x, y, z).
  constexpr Vector vec() const { return Vector(x_, y_, z_); }

  /// @brief Every part equal. Note q and -q are the same rotation: see angle_to().
  constexpr bool operator==(const Quaternion &other) const = default;

  /// @brief The 4D dot product.
  constexpr T dot(const Quaternion &o) const {
    return w_ * o.w_ + x_ * o.x_ + y_ * o.y_ + z_ * o.z_;
  }

  /// @brief The squared norm.
  constexpr T norm_squared() const { return dot(*this); }

  /// @brief The norm (1 for a rotation), without overflow or underflow in
  ///        between for very large or very small parts.
  T norm() const {
    const T n2 = norm_squared();
    if (std::isfinite(n2) && n2 >= std::numeric_limits<T>::min()) {
      return std::sqrt(n2);
    }
    // very large or very small (or zero, or not a number): scale first
    const T s = largest_part();
    if (s == T(0)) {
      return T(0);
    }
    return s * scaled_by(T(1) / s).norm_squared_sqrt();
  }

  /**
   * @brief This quaternion scaled to unit length.
   * @return The unit quaternion, or the identity if this one is zero. All of it is not a number
   *         if any part of this one is not, or is infinite.
   */
  Quaternion normalized() const {
    const T n2 = norm_squared();
    if (std::isfinite(n2) && n2 >= std::numeric_limits<T>::min()) {
      const T n = std::sqrt(n2);
      return Quaternion(w_ / n, x_ / n, y_ / n, z_ / n);
    }
    // very large or very small (or zero, or not a number): scale first
    const T s = largest_part();
    if (s == T(0)) {
      return identity();
    }
    const Quaternion q = scaled_by(T(1) / s);
    const T n = q.norm_squared_sqrt();
    return Quaternion(q.w_ / n, q.x_ / n, q.y_ / n, q.z_ / n);
  }

  /// @brief Normalize in place (see normalized()). @return This quaternion.
  Quaternion &normalize() {
    *this = normalized();
    return *this;
  }

  /// @brief The conjugate (w, -x, -y, -z): the inverse rotation for a unit quaternion.
  constexpr Quaternion conjugate() const { return Quaternion(w_, -x_, -y_, -z_); }

  /// @brief The inverse; for a unit quaternion the conjugate. The identity if this one is zero.
  constexpr Quaternion inverse() const {
    T n2 = norm_squared();
    if (n2 == T(0)) {
      return identity();
    }
    return Quaternion(w_ / n2, -x_ / n2, -y_ / n2, -z_ / n2);
  }

  /// @brief The Hamilton product: (*this * rhs) applies rhs first, then *this.
  constexpr Quaternion operator*(const Quaternion &rhs) const {
    return Quaternion(w_ * rhs.w_ - x_ * rhs.x_ - y_ * rhs.y_ - z_ * rhs.z_,
                      w_ * rhs.x_ + x_ * rhs.w_ + y_ * rhs.z_ - z_ * rhs.y_,
                      w_ * rhs.y_ - x_ * rhs.z_ + y_ * rhs.w_ + z_ * rhs.x_,
                      w_ * rhs.z_ + x_ * rhs.y_ - y_ * rhs.x_ + z_ * rhs.w_);
  }

  /// @brief The Hamilton product, in place: *this = *this * rhs.
  constexpr Quaternion &operator*=(const Quaternion &rhs) {
    *this = *this * rhs;
    return *this;
  }

  /// @brief The same rotation, sign flipped: -q turns as q does.
  constexpr Quaternion operator-() const { return Quaternion(-w_, -x_, -y_, -z_); }

  /**
   * @brief Rotate a vector: q v q*, for a unit quaternion.
   * @param v The vector.
   * @return The rotated vector.
   */
  constexpr Vector rotate(const Vector &v) const {
    // v' = v + 2w (u x v) + 2 u x (u x v), u the vector part
    Vector u = vec();
    Vector t = u.cross(v) * T(2);
    return v + t * w_ + u.cross(t);
  }

  /// @brief Rotate a vector (see rotate()).
  constexpr Vector operator*(const Vector &v) const { return rotate(v); }

  /**
   * @brief Roll, pitch and yaw (intrinsic Z-Y-X, as ROS's tf2 getRPY).
   * @return The angles: roll and yaw in [-pi, pi], pitch in [-pi/2, pi/2].
   *         from_euler() of them gives back this rotation to within a few ULPs,
   *         at every pitch.
   * @note At pitch = +-pi/2 (gimbal lock) roll and yaw are not unique: roll is
   *       then 0 and yaw carries the whole turn about z. Beside the lock, roll
   *       and yaw each depend sharply on the rotation, though together they
   *       still reproduce it.
   */
  Euler to_euler() const {
    Quaternion q = normalized();
    Euler e;
    // the rotation matrix's first column is (cos p cos y, cos p sin y, -sin p):
    // pitch from atan2 of its sine and cosine stays accurate up to the lock
    const T sinp = T(2) * (q.w_ * q.y_ - q.z_ * q.x_);
    const T r00 = T(1) - T(2) * (q.y_ * q.y_ + q.z_ * q.z_);
    const T r10 = T(2) * (q.w_ * q.z_ + q.x_ * q.y_);
    const T cosp = std::hypot(r00, r10);
    e.pitch = std::atan2(sinp, cosp);
    // at the lock (cos p at rounding level) the roll is taken as 0
    e.roll = cosp <= T(4) * std::numeric_limits<T>::epsilon()
                 ? T(0)
                 : std::atan2(T(2) * (q.w_ * q.x_ + q.y_ * q.z_),
                              T(1) - T(2) * (q.x_ * q.x_ + q.y_ * q.y_));
    // yaw: what is left, about z, after the pitch and the roll. Near the lock
    // the roll and yaw axes nearly coincide, and the roll's error (rounding over
    // cos p) is taken up here, so the three still give back the rotation.
    const Quaternion rest =
        q * (from_axis_angle(Vector::unit_y(), e.pitch) * from_axis_angle(Vector::unit_x(), e.roll))
                .conjugate();
    e.yaw = std::remainder(T(2) * std::atan2(rest.z_, rest.w_), T(2) * std::numbers::pi_v<T>);
    return e;
  }

  /**
   * @brief The rotation as an axis and an angle.
   * @return The axis (unit) and angle in [0, pi]; for the identity, unit_x() and 0.
   */
  AxisAngle to_axis_angle() const {
    Quaternion q = normalized();
    if (q.w_ < T(0)) {
      q = -q; // the shorter way round: angle in [0, pi]
    }
    Vector v = q.vec();
    T s = v.magnitude();
    if (s == T(0)) {
      return AxisAngle{};
    }
    // (a NaN rotation stays NaN)
    return AxisAngle{v / s, T(2) * std::atan2(s, q.w_)};
  }

  /// @brief The rotation vector: axis times angle (radians), the angle in [0, pi].
  ///        Exact for small rotations too (no cut-off below some angle).
  Vector to_rotation_vector() const {
    Quaternion q = normalized();
    if (q.w_ < T(0)) {
      q = -q;
    }
    Vector v = q.vec();
    T s = v.magnitude();
    if (s == T(0)) {
      return Vector::zero();
    }
    return v * (T(2) * std::atan2(s, q.w_) / s);
  }

  /// @brief The rotation matrix (row-major; columns are the rotated x, y and z axes).
  std::array<std::array<T, 3>, 3> to_rotation_matrix() const {
    Quaternion q = normalized();
    const T qw = q.w_, qx = q.x_, qy = q.y_, qz = q.z_;
    return {{{T(1) - T(2) * (qy * qy + qz * qz), T(2) * (qx * qy - qw * qz),
              T(2) * (qx * qz + qw * qy)},
             {T(2) * (qx * qy + qw * qz), T(1) - T(2) * (qx * qx + qz * qz),
              T(2) * (qy * qz - qw * qx)},
             {T(2) * (qx * qz - qw * qy), T(2) * (qy * qz + qw * qx),
              T(1) - T(2) * (qx * qx + qy * qy)}}};
  }

  /**
   * @brief The angle of the rotation that takes this one to another.
   * @param other The other rotation.
   * @return Radians in [0, pi]; 0 for the same rotation, whatever the signs.
   */
  T angle_to(const Quaternion &other) const {
    Quaternion d = conjugate() * other;
    return T(2) * std::atan2(d.vec().magnitude(), std::abs(d.w_));
  }

  /**
   * @brief Split this rotation into a swing and a twist about a direction: *this == swing * twist.
   * @param direction The twist axis, in the frame the rotation acts on; need not be unit length.
   * @return The twist (about \p direction) and the swing (about an axis
   *         perpendicular to it). For direction = up, the swing is the tilt and
   *         the twist the turn about the vertical: the heading for a level body,
   *         but not the Euler yaw once it tilts. A zero \p direction gives this
   *         rotation as the swing and the identity as the twist.
   */
  SwingTwist swing_twist(const Vector &direction) const {
    Vector d = direction.normalized();
    Quaternion q = normalized();
    Vector p = q.vec().projected_onto(d);
    Quaternion twist(q.w_, p.x(), p.y(), p.z());
    if (d.magnitude_squared() == T(0) || twist.norm() == T(0)) {
      // no direction, or a half turn about an axis perpendicular to it: no twist
      return SwingTwist{q, identity()};
    }
    twist.normalize();
    return SwingTwist{q * twist.conjugate(), twist};
  }

  /**
   * @brief This rotation advanced by a body-frame angular velocity over a step.
   * @param body_rate Angular velocity in the rotated (body) frame, rad/s, as a gyroscope reads it.
   * @param dt The step, seconds.
   * @return (*this * exp(body_rate * dt / 2)), normalized.
   */
  Quaternion integrated(const Vector &body_rate, T dt) const {
    return (*this * from_rotation_vector(body_rate * dt)).normalized();
  }

  /**
   * @brief Spherical linear interpolation, the shorter way round.
   * @param a The rotation at t = 0.
   * @param b The rotation at t = 1.
   * @param t The fraction, usually in [0, 1].
   * @return The interpolated unit rotation.
   */
  static Quaternion slerp(const Quaternion &a, const Quaternion &b, T t) {
    Quaternion qa = a.normalized();
    Quaternion qb = b.normalized();
    T d = qa.dot(qb);
    if (d < T(0)) {
      qb = -qb;
      d = -d;
    }
    if (d > T(1) - std::numeric_limits<T>::epsilon()) {
      // the same to rounding (acos would lose the angle): linear, then normalize
      return Quaternion(qa.w_ + t * (qb.w_ - qa.w_), qa.x_ + t * (qb.x_ - qa.x_),
                        qa.y_ + t * (qb.y_ - qa.y_), qa.z_ + t * (qb.z_ - qa.z_))
          .normalized();
    }
    T theta = std::acos(std::clamp(d, T(-1), T(1)));
    T s = std::sin(theta);
    T wa = std::sin((T(1) - t) * theta) / s;
    T wb = std::sin(t * theta) / s;
    return Quaternion(wa * qa.w_ + wb * qb.w_, wa * qa.x_ + wb * qb.x_, wa * qa.y_ + wb * qb.y_,
                      wa * qa.z_ + wb * qb.z_);
  }

  /**
   * @brief Whether this quaternion is within a tolerance of another, per part.
   * @param other The other quaternion.
   * @param tolerance The largest difference allowed in each part.
   * @return True if each part is within \p tolerance. q and -q are not near
   *         each other here; compare rotations with angle_to().
   */
  bool is_near(const Quaternion &other, T tolerance) const {
    return std::abs(w_ - other.w_) <= tolerance && std::abs(x_ - other.x_) <= tolerance &&
           std::abs(y_ - other.y_) <= tolerance && std::abs(z_ - other.z_) <= tolerance;
  }

protected:
  T largest_part() const {
    // (std::max() leaves out a NaN that is not the first, and squares add up to one only with one)
    const T squares = norm_squared();
    return std::isnan(squares) ? squares
                               : std::max({std::abs(w_), std::abs(x_), std::abs(y_), std::abs(z_)});
  }
  Quaternion scaled_by(T k) const { return Quaternion(w_ * k, x_ * k, y_ * k, z_ * k); }
  T norm_squared_sqrt() const { return std::sqrt(norm_squared()); }

  T w_{1};
  T x_{0};
  T y_{0};
  T z_{0};
};

/// @brief A rotation split into a swing (about an axis perpendicular to a
///        given direction) and a twist (about that direction), as swing * twist.
template <typename T> struct SwingTwist {
  Quaternion<T> swing; ///< The part that tilts the direction.
  Quaternion<T> twist; ///< The part about the direction.
};

typedef Quaternion<float> Quaternionf;    ///< Typedef for 32 bit floating point quaternions.
typedef Quaternion<double> Quaternionf64; ///< Typedef for 64 bit floating point quaternions.
} // namespace espp

#include "quaternion_formatters.hpp"
