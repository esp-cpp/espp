#pragma once

#include <memory>
#include <set>
#include <vector>

namespace espp::py_detail {
/// What a renderer looks at until the next picture begins, for the bindings of render2d and
/// render3d.
class Kept {
public:
  /// The next picture begins, so what was drawn in the last one may go.
  void begin() { now_.clear(); }
  /// Keep something that a renderer looks into, and not only at where it is.
  void hold(const std::shared_ptr<const void> &owner) { now_.push_back(owner); }
  /// Keep something that a renderer knows by where it is in memory. What was drawn before may be
  /// gone, and this in its place: then has_changed() would not see that it is another one.
  /// @return Whether that may be, so that the renderer has to forget() what it has shown.
  [[nodiscard]] bool keep(const std::shared_ptr<const void> &owner) {
    if (owner == nullptr)
      return false;
    hold(owner);
    if (seen_.contains(owner))
      return false;
    const bool any_gone = std::erase_if(seen_, [](const auto &one) { return one.expired(); }) > 0;
    seen_.insert(owner);
    return any_gone;
  }

private:
  std::vector<std::shared_ptr<const void>> now_{};
  std::set<std::weak_ptr<const void>, std::owner_less<>> seen_{}; ///< in all pictures
};
} // namespace espp::py_detail
