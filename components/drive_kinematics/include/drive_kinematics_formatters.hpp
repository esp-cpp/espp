#pragma once

#include "format.hpp"

template <> struct fmt::formatter<espp::Twist2d> {
  template <typename ParseContext> constexpr auto parse(ParseContext &ctx) const {
    return ctx.begin();
  }

  template <typename FormatContext> auto format(const espp::Twist2d &t, FormatContext &ctx) const {
    return fmt::format_to(ctx.out(), "Twist2d {{vx: {} m/s, vy: {} m/s, wz: {} rad/s}}", t.vx,
                          t.vy, t.wz);
  }
};

template <> struct fmt::formatter<espp::Pose2d> {
  template <typename ParseContext> constexpr auto parse(ParseContext &ctx) const {
    return ctx.begin();
  }

  template <typename FormatContext> auto format(const espp::Pose2d &p, FormatContext &ctx) const {
    return fmt::format_to(ctx.out(), "Pose2d {{x: {} m, y: {} m, yaw: {} rad}}", p.x, p.y, p.yaw);
  }
};
