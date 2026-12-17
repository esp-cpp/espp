#include "gfps.hpp"

#include <algorithm>
#include <atomic>
#include <memory>
#include <mutex>
#include <vector>

static espp::Logger logger({.tag = "GFPS OS", .level = espp::gfps::LOG_LEVEL});

static std::chrono::system_clock::time_point s_start_time;

// Timer handles
//
// Every timer is a one-shot HighResolutionTimer. The nearby SDK
// (nearby_fp_client.c) starts timers in exactly two places:
//
// - OnAccountKeyWrite() starts a DiscardPendingAccountKey timer and discards
//   the handle: that timer is never cancelled.
// - ScheduleAddressRotation() keeps the handle in address_rotation_task. Its
//   callback (MaybeRotateBleAddress) starts with ScheduleAddressRotation(),
//   which takes the handle out of address_rotation_task and cancels it, i.e. a
//   fired rotation timer is cancelled from its own callback, before the
//   callback returns, and never after. (nearby_fp_client_Init() only forgets
//   the handle.)
//
// So once a callback has returned, the SDK holds no handle of that timer: a
// timer is deleted after it fired as well as after it was cancelled (without
// the former, every account key write leaked a timer). Deletion is deferred to
// the next StartTimer / CancelTimer (nearby_platform_Cleanup), because the SDK
// cancels timers from inside timer callbacks, including the running one, which
// cannot delete itself.
//
// The SDK reads and writes address_rotation_task from the esp_timer task and
// from the application's task without synchronization, so a cancel could
// still race a rotation timer that just fired. To make such a late cancel
// harmless, CancelTimer only touches handles that are still alive
// (s_live_timers); a handle that was already deleted is ignored.
static std::mutex s_timers_mutex;
// Timers that are created and not yet deleted
static std::vector<espp::HighResolutionTimer *> s_live_timers;
// Timers that fired or were cancelled, to delete at the next cleanup
static std::vector<espp::HighResolutionTimer *> s_timers_to_delete;
// The timer whose callback is running (all of them run on the esp_timer task),
// which must not be deleted from its own callback.
static std::atomic<espp::HighResolutionTimer *> s_running_timer{nullptr};
// Whether timers may be started: from nearby_platform_OsInit() (called by
// nearby_fp_client_Init()) until nearby_platform_DeleteAllTimers(). Changed
// and checked with s_timers_mutex held.
static bool s_timers_enabled{false};

template <typename T> static bool contains(const std::vector<T> &v, const T &value) {
  return std::find(v.begin(), v.end(), value) != v.end();
}

// Schedule a live timer for deletion (with s_timers_mutex held). Every timer in
// s_timers_to_delete is also in s_live_timers until it is deleted.
static void schedule_delete(espp::HighResolutionTimer *t) {
  if (!contains(s_timers_to_delete, t)) {
    s_timers_to_delete.push_back(t);
  }
}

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
    // no longer alive: a later cancel of one of these handles is ignored
    for (auto t : to_delete) {
      s_live_timers.erase(std::remove(s_live_timers.begin(), s_live_timers.end(), t),
                          s_live_timers.end());
    }
  }
  logger.debug("cleaning up {} timers", to_delete.size());
  // (outside the lock: a timer's destructor waits for its callback, which may
  // itself cancel a timer)
  for (auto t : to_delete) {
    delete t;
  }
}

// Stops and deletes every timer, and refuses new ones until the next
// nearby_platform_OsInit(). Called by espp::gfps::deinit(): the SDK has no
// teardown, and its address-rotation timer reschedules itself forever (with
// this platform it only reschedules: nearby_platform_IsInPairingMode() is
// always true, so it never rotates), while nearby_fp_client_Init() forgets its
// handle, so after a re-init nothing could cancel it anymore.
void nearby_platform_DeleteAllTimers() {
  std::vector<espp::HighResolutionTimer *> to_delete;
  {
    std::lock_guard<std::mutex> lock(s_timers_mutex);
    // a callback that is running may start a timer: refuse it
    s_timers_enabled = false;
    to_delete.swap(s_live_timers);
    s_timers_to_delete.clear();
    for (auto t : to_delete) {
      t->stop();
    }
  }
  logger.debug("deleting all {} timers", to_delete.size());
  // (outside the lock: a timer's destructor waits for its running callback,
  // which may cancel a timer; that cancel is ignored, the timer is no longer
  // alive)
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
  // delete the timers that fired or were cancelled since the last call
  nearby_platform_Cleanup();

  logger.debug("starting timer with delay {} ms", delay_ms);
  // the callback records which timer is running (see nearby_platform_Cleanup)
  auto self = std::make_shared<espp::HighResolutionTimer *>(nullptr);
  auto *timer = new espp::HighResolutionTimer(espp::HighResolutionTimer::Config{
      .name = "gfps timer",
      .callback =
          [callback, self]() {
            auto *t = *self;
            s_running_timer = t;
            callback();
            s_running_timer = nullptr;
            // a one-shot that fired is not used by the SDK anymore (see the
            // top of this file): delete it at the next cleanup, unless it is
            // already being deleted (nearby_platform_DeleteAllTimers)
            std::lock_guard<std::mutex> lock(s_timers_mutex);
            if (contains(s_live_timers, t)) {
              schedule_delete(t);
            }
          },
      .log_level = espp::gfps::LOG_LEVEL,
  });
  *self = timer;
  if (timer == nullptr) {
    logger.error("failed to create timer");
    return nullptr;
  }
  // start it and make it alive atomically (with respect to cancels, cleanups
  // and deinit); starting does not wait for anything, and a callback that runs
  // right away waits for the lock before it uses the list
  uint64_t delay_us = uint64_t(delay_ms) * uint64_t(1000);
  bool enabled = false;
  bool started = false;
  {
    std::lock_guard<std::mutex> lock(s_timers_mutex);
    enabled = s_timers_enabled;
    if (enabled) {
      started = timer->oneshot(delay_us);
      if (started) {
        s_live_timers.push_back(timer);
      }
    }
  }
  if (!started) {
    if (!enabled) {
      // deinitialized (the SDK accepts a null handle)
      logger.debug("not starting a timer: deinitialized");
    } else {
      logger.error("failed to start timer");
    }
    // never started, so its callback cannot run
    delete timer;
    return nullptr;
  }
  return timer;
}

// Cancels a timer
//
// timer - Timer handle returned by StartTimer.
nearby_platform_status nearby_platform_CancelTimer(void *timer) {
  auto *t = (espp::HighResolutionTimer *)timer;
  if (!t)
    return kNearbyStatusError;
  {
    std::lock_guard<std::mutex> lock(s_timers_mutex);
    if (!contains(s_live_timers, t)) {
      // already fired and deleted: nothing left to cancel
      logger.debug("timer already deleted");
      return kNearbyStatusOK;
    }
    logger.debug("canceling timer");
    // stop it now (a cancelled timer must not fire; stopping from a timer
    // callback is fine, and stop() does not wait for a running callback), but
    // delete it later: this may be called from within the timer's own
    // callback. (Under the lock, so the timer cannot be deleted meanwhile.)
    t->stop();
    schedule_delete(t);
  }
  // clean up the timers that should be deleted (except a running one)
  nearby_platform_Cleanup();
  return kNearbyStatusOK;
}

// Initializes OS module
nearby_platform_status nearby_platform_OsInit() {
  s_start_time = std::chrono::system_clock::now();
  {
    std::lock_guard<std::mutex> lock(s_timers_mutex);
    s_timers_enabled = true;
  }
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
