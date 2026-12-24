#pragma once

// What the linkage console's five-bar and four-bar sides share: a JSON writer
// and the names the espp.linkage/1 files use.

#include <cmath>
#include <concepts>
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <string>
#include <string_view>

#include "linkage_types.hpp"
#include "vector2d.hpp"

namespace espp::linkage_console {

using V = Vector2d<double>;

namespace detail {
/// A minimal JSON writer (objects, arrays, strings, numbers, booleans).
class Json {
public:
  Json &begin_object() { return open('{'); }
  Json &end_object() { return close('}'); }
  Json &begin_array() { return open('['); }
  Json &end_array() { return close(']'); }
  Json &key(std::string_view k) {
    comma();
    string_literal(k);
    out_ += ':';
    after_key_ = true;
    return *this;
  }
  Json &value(std::string_view s) {
    comma();
    string_literal(s);
    return *this;
  }
  Json &value(const char *s) { return value(std::string_view(s)); }
  Json &value(bool b) {
    comma();
    out_ += b ? "true" : "false";
    return *this;
  }
  Json &value(int n) {
    comma();
    out_ += std::to_string(n);
    return *this;
  }
  /// A number with 10 significant digits; null when it is not finite.
  Json &value(double d) {
    comma();
    if (!std::isfinite(d)) {
      out_ += "null";
      return *this;
    }
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.10g", d);
    out_ += buf;
    return *this;
  }
  Json &value(float f) { return value(static_cast<double>(f)); }
  /// A number with as many digits as it takes to read the same one back: for a file.
  Json &exact(double d) {
    comma();
    if (!std::isfinite(d)) {
      out_ += "null";
      return *this;
    }
    char buf[32];
    for (int digits = 10; digits <= 17; digits++) {
      std::snprintf(buf, sizeof(buf), "%.*g", digits, d);
      if (std::strtod(buf, nullptr) == d)
        break;
    }
    out_ += buf;
    return *this;
  }
  /// A point as [x, y], exactly.
  Json &exact(const V &v) { return begin_array().exact(v.x()).exact(v.y()).end_array(); }
  /// A point as [x, y].
  template <std::floating_point T> Json &value(const Vector2d<T> &v) {
    begin_array();
    value(v.x());
    value(v.y());
    return end_array();
  }
  Json &null() {
    comma();
    out_ += "null";
    return *this;
  }
  /// Raw JSON, already formatted.
  Json &raw(std::string_view json) {
    comma();
    out_ += json;
    return *this;
  }
  template <typename T> Json &field(std::string_view k, const T &v) { return key(k).value(v); }
  const std::string &str() const { return out_; }

private:
  Json &open(char c) {
    comma();
    out_ += c;
    first_ = true;
    return *this;
  }
  Json &close(char c) {
    out_ += c;
    first_ = false;
    return *this;
  }
  void comma() {
    if (after_key_) {
      after_key_ = false;
      return;
    }
    if (!first_ && !out_.empty())
      out_ += ',';
    first_ = false;
  }
  void string_literal(std::string_view s) {
    out_ += '"';
    for (char c : s) {
      if (c == '"' || c == '\\') {
        out_ += '\\';
        out_ += c;
      } else if (static_cast<unsigned char>(c) < 0x20) {
        char buf[8];
        std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned char>(c));
        out_ += buf;
      } else {
        out_ += c;
      }
    }
    out_ += '"';
  }
  std::string out_;
  bool first_{true};
  bool after_key_{false};
};

// (by reference: CI's cppcheck asks for an enum parameter to be one)
inline const char *side_name(const linkage::Side &s) {
  return s == linkage::Side::Left ? "left" : "right";
}

/// Whether an angle range of a file cannot be meant: over 8 turns, or over a whole turn, which
/// leaves nothing out. It is in degrees then, most likely.
template <typename Range> bool in_degrees(const Range &range) {
  constexpr double whole = 2 * std::numbers::pi;
  return std::abs(range.min) > 50 || std::abs(range.max) > 50 ||
         range.max - range.min > whole * (1 + 1e-6);
}

/// A point the page gave (in double), for a solver of another precision.
template <std::floating_point T> Vector2d<T> to(const V &v) {
  return Vector2d<T>(static_cast<T>(v.x()), static_cast<T>(v.y()));
}
} // namespace detail

} // namespace espp::linkage_console
