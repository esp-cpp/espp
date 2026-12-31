#pragma once

#include <atomic>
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
    if (!seen_.insert(owner).second || forgotten_.load(std::memory_order_relaxed))
      return false; // (there is nothing yet that could be taken for what was shown)
    const bool any_gone = std::erase_if(seen_, [](const auto &one) { return one.expired(); }) > 0;
    forgotten_.store(any_gone, std::memory_order_relaxed);
    return any_gone;
  }
  /// Some of the picture is rendered, by any thread.
  void shown() { forgotten_.store(false, std::memory_order_relaxed); }

private:
  std::vector<std::shared_ptr<const void>> now_{};
  std::set<std::weak_ptr<const void>, std::owner_less<>> seen_{}; ///< in all pictures
  /// Whether nothing was rendered since the renderer forgot what it has shown, or at all. (To look
  /// for what is gone takes a while, so it is not done for each of many new things)
  std::atomic<bool> forgotten_{true};
};
} // namespace espp::py_detail
