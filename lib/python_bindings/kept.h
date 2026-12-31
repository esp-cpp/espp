#pragma once

#include <atomic>
#include <cstddef>
#include <memory>
#include <set>
#include <vector>

namespace espp::py_detail {
/// What a renderer looks at until the next picture begins, for the bindings of render2d and
/// render3d.
class Kept {
public:
  /// The next picture begins, so what was drawn in the last one may go.
  void begin() {
    now_.clear();
    looked_at_ = 0;
    if (forgotten_.load(std::memory_order_relaxed))
      seen_.clear(); // (none of it was shown)
  }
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
    // To look for what is gone takes a while, and there may be many new ones in a picture: after
    // the first time it takes less at some point to make all of the picture anew
    const bool is_first = looked_at_ == 0;
    looked_at_ += seen_.size();
    const bool may_be_gone =
        (!is_first && looked_at_ > kMostLookedAt) ||
        std::erase_if(seen_, [](const auto &one) { return one.expired(); }) > 0;
    forgotten_.store(may_be_gone, std::memory_order_relaxed);
    return may_be_gone;
  }
  /// Some of the picture is rendered, by any thread.
  void shown() { forgotten_.store(false, std::memory_order_relaxed); }

private:
  static constexpr size_t kMostLookedAt = 250'000; ///< in a picture, which takes some 2 ms

  std::vector<std::shared_ptr<const void>> now_{};
  std::set<std::weak_ptr<const void>, std::owner_less<>> seen_{}; ///< since it forgot
  size_t looked_at_{0}; ///< how many of them there were in all searches for this picture
  /// Whether nothing was rendered since the renderer forgot what it has shown, or at all.
  std::atomic<bool> forgotten_{true};
};
} // namespace espp::py_detail
