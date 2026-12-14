#include "gfps.hpp"

#include <algorithm>
#include <atomic>
#include <memory>
#include <mutex>
#include <vector>

static espp::Logger logger({.tag = "GFPS OS", .level = espp::gfps::LOG_LEVEL});

static std::chrono::system_clock::time_point s_start_time;

// Cancelled timers, deleted later: the SDK cancels timers from inside timer
// callbacks (including the one running), and from other tasks.
static std::mutex s_timers_mutex;
static std::vector<espp::HighResolutionTimer *> s_timers_to_delete;
// The timer whose callback is running (all of them run on the esp_timer task),
// which must not be deleted from its own callback.
static std::atomic<espp::HighResolutionTimer *> s_running_timer{nullptr};

void nearby_platform_Cleanup() {
  std::vector<espp::HighResolutionTimer *> to_delete;
  {
    std::lock_guard<std::mutex> lock(s_timers_mutex);
    to_delete.swap(s_timers_to_delete);
    // keep the running timer for a later cleanup
    auto running = std::find(to_delete.begin(), to_delete.end(), s_running_timer.load());
    if (running != to_delete.end()) {
      s_timers_to_delete.push_back(*running);
      to_delete.erase(running);
    }
  }
  logger.debug("cleaning up {} timers", to_delete.size());
  // (outside the lock: a timer's destructor waits for its callback, which may
  // itself cancel a timer)
  for (auto t : to_delete) {
    delete t;
  }
}

/////////////////PLATFORM///////////////////////

// Gets current time in ms.
unsigned int nearby_platform_GetCurrentTimeMs() {
  auto now = std::chrono::system_clock::now();
  auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - s_start_time);
  return elapsed.count();
}

// Starts a timer. Returns an opaque timer handle or null on error.
//
// callback - Function to call when timer matures.
// delay_ms - Number of milliseconds to run the timer.
void *nearby_platform_StartTimer(void (*callback)(), unsigned int delay_ms) {
  logger.debug("starting timer with delay {} ms", delay_ms);
  // the callback records which timer is running (see nearby_platform_Cleanup)
  auto self = std::make_shared<espp::HighResolutionTimer *>(nullptr);
  auto *timer = new espp::HighResolutionTimer(espp::HighResolutionTimer::Config{
      .name = "gfps timer",
      .callback =
          [callback, self]() {
            s_running_timer = *self;
            callback();
            s_running_timer = nullptr;
          },
      .log_level = espp::gfps::LOG_LEVEL,
  });
  *self = timer;
  if (timer == nullptr) {
    logger.error("failed to create timer");
    return nullptr;
  }
  uint64_t delay_us = uint64_t(delay_ms) * uint64_t(1000);
  if (!timer->oneshot(delay_us)) {
    logger.error("failed to start timer");
    delete timer;
    return nullptr;
  }
  return timer;
}

// Cancels a timer
//
// timer - Timer handle returned by StartTimer.
nearby_platform_status nearby_platform_CancelTimer(void *timer) {
  // clean up any timers that should be deleted
  nearby_platform_Cleanup();

  // add this timer to the list of timers to delete
  auto *t = (espp::HighResolutionTimer *)timer;
  if (!t)
    return kNearbyStatusError;
  logger.debug("canceling timer");
  // stop it now (a cancelled timer must not fire; stopping from a timer
  // callback is fine), but delete it later: this may be called from within
  // the timer's own callback.
  t->stop();
  std::lock_guard<std::mutex> lock(s_timers_mutex);
  if (std::find(s_timers_to_delete.begin(), s_timers_to_delete.end(), t) ==
      s_timers_to_delete.end()) {
    s_timers_to_delete.push_back(t);
  }
  return kNearbyStatusOK;
}

// Initializes OS module
nearby_platform_status nearby_platform_OsInit() {
  s_start_time = std::chrono::system_clock::now();
  return kNearbyStatusOK;
}

// Starts ringing
//
// `command` - the requested ringing state as a bitmap:
// Bit 1 (0x01): ring right
// Bit 2 (0x02): ring left
// Bit 3 (0x04): ring case
// Alternatively, `command` hold a special value of 0xFF to ring all
// components that can ring.
// `timeout` - the timeout in deciseconds. The timeout overrides the one already
// in effect if any component of the device is already ringing.
nearby_platform_status nearby_platform_Ring(uint8_t command, uint16_t timeout) {
  // TODO: implement
  return kNearbyStatusOK;
}
