#pragma once

#include "format.hpp"

// for allowing easy serialization/printing of the
// espp::Quaternion<type>, as (w,x,y,z)
template <typename Value> struct fmt::formatter<espp::Quaternion<Value>> {
  template <typename ParseContext> constexpr auto parse(ParseContext &ctx) const {
    return ctx.begin();
  }

  template <typename FormatContext>
  auto format(espp::Quaternion<Value> const &q, FormatContext &ctx) const {
    return fmt::format_to(ctx.out(), "({},{},{},{})", q.w(), q.x(), q.y(), q.z());
  }
};
