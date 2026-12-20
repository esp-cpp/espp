#pragma once

#include "format.hpp"

// for allowing easy serialization/printing of the
// espp::BasicTwist2d<type>
template <typename Value> struct fmt::formatter<espp::BasicTwist2d<Value>> {
  template <typename ParseContext> constexpr auto parse(ParseContext &ctx) const {
    return ctx.begin();
  }

  template <typename FormatContext>
  auto format(espp::BasicTwist2d<Value> const &t, FormatContext &ctx) const {
    return fmt::format_to(ctx.out(), "Twist2d {{vx: {} m/s, vy: {} m/s, wz: {} rad/s}}", t.vx, t.vy,
                          t.wz);
  }
};
