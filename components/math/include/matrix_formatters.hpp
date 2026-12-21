#pragma once

#include "format.hpp"

// for allowing easy serialization/printing of the
// espp::Matrix<type, rows, cols>, one bracketed row after another
template <typename Value, size_t R, size_t C> struct fmt::formatter<espp::Matrix<Value, R, C>> {
  template <typename ParseContext> constexpr auto parse(ParseContext &ctx) const {
    return ctx.begin();
  }

  template <typename FormatContext>
  auto format(espp::Matrix<Value, R, C> const &m, FormatContext &ctx) const {
    auto out = fmt::format_to(ctx.out(), "[");
    for (size_t r = 0; r < R; r++) {
      out = fmt::format_to(out, "{}[", r ? ", " : "");
      for (size_t c = 0; c < C; c++) {
        out = fmt::format_to(out, "{}{}", c ? ", " : "", m(r, c));
      }
      out = fmt::format_to(out, "]");
    }
    return fmt::format_to(out, "]");
  }
};
