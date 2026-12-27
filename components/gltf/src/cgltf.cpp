/* The parser itself is one header, https://github.com/jkuhlmann/cgltf (MIT license), with some
   fixes: https://github.com/esp-cpp/cgltf, branch espp. */
#if defined(_MSC_VER)
#ifndef _CRT_SECURE_NO_WARNINGS
#define _CRT_SECURE_NO_WARNINGS
#endif
#pragma warning(push, 0)
#endif
#include <array>
#include <clocale>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {
/// A number of the file, of up to 127 letters. atof() alone takes it as numbers are written where
/// the program's user lives, which may be with a comma.
double to_number(const char *text) {
  const char *const point = std::strchr(text, '.');
  const char *const local = std::localeconv()->decimal_point;
  if (point == nullptr || std::strcmp(local, ".") == 0)
    return std::atof(text);
  std::array<char, 160> number;
  std::snprintf(number.data(), number.size(), "%.*s%s%s", static_cast<int>(point - text), text,
                local, point + 1);
  return std::atof(number.data());
}
} // namespace

#define CGLTF_ATOF(text) to_number(text)
#define CGLTF_IMPLEMENTATION
#include "parser.hpp"
#if defined(_MSC_VER)
#pragma warning(pop)
#endif
