#pragma once

#include "format.hpp"

// for allowing easy serialization/printing of the
// espp::BasicPose2d<type>
template <typename Value> struct fmt::formatter<espp::BasicPose2d<Value>> {
  template <typename ParseContext> constexpr auto parse(ParseContext &ctx) const {
    return ctx.begin();
  }

  template <typename FormatContext>
  auto format(espp::BasicPose2d<Value> const &p, FormatContext &ctx) const {
    return fmt::format_to(ctx.out(), "Pose2d {{x: {} m, y: {} m, yaw: {} rad}}", p.x, p.y, p.yaw);
  }
};
