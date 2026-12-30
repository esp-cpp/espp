#pragma once

// What the two halves of the Scene Lab say things with: JSON for the page, and numbers for
// programs.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <span>
#include <string>
#include <string_view>
#include <utility>

#include "vector3d.hpp"

namespace espp::scene_lab {
/// Writes JSON.
class Json {
public:
  Json &open(char what) {
    comma();
    text_ += what;
    first_ = true;
    return *this;
  }
  Json &close(char what) {
    text_ += what;
    first_ = false;
    return *this;
  }
  Json &key(std::string_view name) {
    comma();
    quote(name);
    text_ += ':';
    first_ = true; // (what comes next takes no comma)
    return *this;
  }
  Json &text(std::string_view value) {
    comma();
    quote(value);
    return *this;
  }
  Json &yes(bool value) { return raw(value ? "true" : "false"); }
  Json &number(size_t value) { return raw(std::to_string(value)); }
  Json &number(int value) { return raw(std::to_string(value)); }
  Json &number(float value) {
    if (!std::isfinite(value))
      return raw("null");
    std::array<char, 32> digits{};
    std::snprintf(digits.data(), digits.size(), "%.6g", static_cast<double>(value));
    return raw(digits.data());
  }
  Json &numbers(std::span<const float> values) {
    open('[');
    for (const float value : values)
      number(value);
    return close(']');
  }
  Json &vector(const Vector3f &v) { return numbers(std::array{v.x(), v.y(), v.z()}); }
  /// Something that is JSON already.
  Json &object(std::string_view json) { return raw(json); }
  std::string take() { return std::move(text_); }

private:
  Json &raw(std::string_view value) {
    comma();
    text_ += value;
    return *this;
  }
  void comma() {
    if (!first_)
      text_ += ',';
    first_ = false;
  }
  void quote(std::string_view value) {
    text_ += '"';
    for (const char c : value) {
      if (static_cast<unsigned char>(c) < 0x20) {
        std::array<char, 8> code{};
        std::snprintf(code.data(), code.size(), "\\u%04x", static_cast<unsigned>(c));
        text_ += code.data();
        continue;
      }
      if (c == '"' || c == '\\')
        text_ += '\\';
      text_ += c;
    }
    text_ += '"';
  }
  std::string text_{};
  bool first_{true};
};

/// A number that is not below or above the others, or another one if it is none.
inline float between(float value, float low, float high, float otherwise) {
  return std::isfinite(value) ? std::clamp(value, low, high) : otherwise;
}
/// A number as a program has it, with so many digits after the point.
inline std::string written(float value, int digits) {
  std::array<char, 64> text{};
  std::snprintf(text.data(), text.size(), "%.*f", digits, static_cast<double>(value));
  std::string found = text.data();
  if (std::strtof(found.c_str(), nullptr) == 0)
    return "0";
  if (found.find('.') == std::string::npos)
    return found + ".0f";
  found.erase(found.find_last_not_of('0') + 1);
  return found + (found.back() == '.' ? "0f" : "f");
}
inline std::string written(const Vector3f &v, int digits) {
  return "Vector(" + written(v.x(), digits) + ", " + written(v.y(), digits) + ", " +
         written(v.z(), digits) + ")";
}
inline float read_back(const std::string &text) { return std::strtof(text.c_str(), nullptr); }

/// A color as a page has it.
inline std::string hex_of(uint16_t color) {
  std::array<char, 16> text{};
  std::snprintf(text.data(), text.size(), "#%02x%02x%02x", (color >> 11) * 255 / 31,
                (color >> 5 & 63) * 255 / 63, (color & 31) * 255 / 31);
  return text.data();
}
/// A color as a program has it.
inline std::string written(uint16_t color) {
  const auto part = [](int value, int most) {
    return std::to_string((value * 255 + most / 2) / most);
  };
  return "rgb565(" + part(color >> 11, 31) + ", " + part(color >> 5 & 63, 63) + ", " +
         part(color & 31, 31) + ")";
}
} // namespace espp::scene_lab
