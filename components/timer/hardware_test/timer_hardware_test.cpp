// Hardware tests of espp::HighResolutionTimer (esp_timer) and espp::Timer (a
// task): timing on the chip's clock, and lifetimes (a callback that is running
// while its timer is destroyed, a timer destroyed by its own callback,
// create / destroy loops). Nothing needs to be wired. See
// test/hardware/README.md.
#include <doctest/doctest.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <new>
#include <string>
#include <thread>

#include <esp_heap_caps.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>

#include "high_resolution_timer.hpp"
#include "run_on_core.hpp"
#include "timer.hpp"

using namespace std::chrono_literals;

namespace {

size_t free_heap() { return heap_caps_get_free_size(MALLOC_CAP_DEFAULT); }

int64_t now_us() { return esp_timer_get_time(); }

// Busy-wait (the esp_timer task preempts the test task, so polling this way
// does not delay the callbacks) until `done()` or `timeout_us` passed.
template <typename F> bool spin_until(F done, int64_t timeout_us) {
  const int64_t deadline = now_us() + timeout_us;
  while (!done()) {
    if (now_us() > deadline)
      return false;
    esp_rom_delay_us(20);
  }
  return true;
}

// What a callback saw, kept outside the timer so the test can read it after the
// timer is gone.
struct CallbackLog {
  std::atomic<int> calls{0};
  std::atomic<int64_t> first_us{0};
  std::atomic<int64_t> last_us{0};
  std::atomic<int64_t> max_interval_us{0};

  void record() {
    const int64_t t = now_us();
    const int64_t last = last_us.exchange(t);
    if (last != 0 && t - last > max_interval_us)
      max_interval_us = t - last;
    if (calls++ == 0)
      first_us = t;
  }
};

espp::HighResolutionTimer::Config hrt_config(const char *name, std::function<void()> callback) {
  return {.name = name, .callback = std::move(callback)};
}

} // namespace

/////////////////////////////////////////////////////////////////////////////
// HighResolutionTimer
/////////////////////////////////////////////////////////////////////////////

TEST_CASE("a periodic HighResolutionTimer calls back at its period") {
  CallbackLog log;
  espp::HighResolutionTimer timer(hrt_config("hrt_periodic", [&log] { log.record(); }));
  CHECK_FALSE(timer.is_running());
  REQUIRE(timer.periodic(1000));
  CHECK(timer.is_running());
  CHECK(timer.is_periodic());
  CHECK(timer.get_period() == 1000);

  std::this_thread::sleep_for(20ms); // settle
  const int c0 = log.calls.load();
  const int64_t t0 = now_us();
  std::this_thread::sleep_for(200ms);
  const int c1 = log.calls.load();
  const int64_t t1 = now_us();
  // (the timer's callbacks count up log.calls between the two reads; cppcheck
  // takes both reads for the same value)
  // cppcheck-suppress duplicateExpression
  const int calls_1khz = c1 - c0;
  const int64_t expected = (t1 - t0) / 1000;
  MESSAGE("1 kHz: " << calls_1khz << " callbacks in " << (t1 - t0) << " us (expected " << expected
                    << "), longest interval " << log.max_interval_us.load() << " us");
  CHECK(std::abs(calls_1khz - expected) <= 3);

  // a new period applies to the running timer
  timer.set_period(2000);
  CHECK(timer.get_period() == 2000);
  std::this_thread::sleep_for(20ms);
  const int c2 = log.calls.load();
  const int64_t t2 = now_us();
  std::this_thread::sleep_for(200ms);
  const int c3 = log.calls.load();
  const int64_t t3 = now_us();
  // cppcheck-suppress duplicateExpression
  const int calls_500hz = c3 - c2;
  MESSAGE("500 Hz: " << calls_500hz << " callbacks in " << (t3 - t2) << " us");
  CHECK(std::abs(calls_500hz - (t3 - t2) / 2000) <= 3);

  // stopped: no more callbacks
  timer.stop();
  CHECK_FALSE(timer.is_running());
  std::this_thread::sleep_for(10ms);
  const int stopped = log.calls;
  std::this_thread::sleep_for(50ms);
  CHECK(log.calls == stopped);
}

TEST_CASE("a oneshot HighResolutionTimer fires once, after its timeout, and can be restarted") {
  CallbackLog log;
  espp::HighResolutionTimer timer(hrt_config("hrt_oneshot", [&log] { log.record(); }));
  for (int round = 1; round <= 3; round++) {
    const int64_t start = now_us();
    REQUIRE(timer.oneshot(20'000));
    CHECK(timer.is_oneshot());
    CHECK(timer.is_running());
    std::this_thread::sleep_for(100ms);
    CHECK(log.calls == round);
    CHECK_FALSE(timer.is_running());
    const int64_t delay = log.last_us - start;
    MESSAGE("oneshot of 20000 us fired after " << delay << " us");
    CHECK(delay >= 20'000);
    CHECK(delay < 23'000);
  }
}

TEST_CASE("destroying a HighResolutionTimer waits for its running callback (#992)") {
  // A callback that is running when the timer is destroyed must finish before
  // the destructor returns: it uses state that the owner frees right after.
  for (bool periodic : {false, true}) {
    for (int i = 0; i < 3; i++) {
      struct State {
        std::atomic<int> calls{0};
        std::atomic<bool> started{false};
        std::atomic<int64_t> finished_us{0};
      };
      auto state = std::make_unique<State>();
      State *s = state.get();
      auto timer = std::make_unique<espp::HighResolutionTimer>(hrt_config("hrt_slow_cb", [s] {
        s->calls++;
        s->started = true;
        std::this_thread::sleep_for(30ms);
        s->finished_us = now_us();
      }));
      REQUIRE((periodic ? timer->periodic(5000) : timer->oneshot(1000)));
      REQUIRE(spin_until([s] { return s->started.load(); }, 200'000));

      const int64_t t0 = now_us();
      timer.reset();
      const int64_t destroyed_us = now_us();
      const int64_t finished_us = s->finished_us;
      MESSAGE(std::string(periodic ? "periodic" : "oneshot")
              << ": the destructor took " << (destroyed_us - t0) << " us");
      CHECK(finished_us != 0);
      CHECK(finished_us <= destroyed_us);

      // and nothing runs any more
      const int calls = s->calls;
      std::this_thread::sleep_for(50ms);
      CHECK(s->calls == calls);
      CHECK(s->finished_us == finished_us);
      state.reset();
    }
  }
}

namespace {
std::unique_ptr<espp::HighResolutionTimer> g_self_timer;
std::atomic<int> g_self_calls{0};
} // namespace

TEST_CASE("a HighResolutionTimer can destroy itself from its own callback (#992)") {
  // the destructor must not wait for the callback it is called from
  const size_t before = free_heap();
  for (bool periodic : {false, true}) {
    g_self_calls = 0;
    g_self_timer = std::make_unique<espp::HighResolutionTimer>(hrt_config("hrt_self", [] {
      g_self_calls++;
      g_self_timer.reset();
    }));
    REQUIRE((periodic ? g_self_timer->periodic(2000) : g_self_timer->oneshot(2000)));
    std::this_thread::sleep_for(50ms);
    CHECK(g_self_calls == 1);
    CHECK(g_self_timer == nullptr);
  }
  std::this_thread::sleep_for(20ms); // esp_timer frees deleted timers in its task
  CHECK(heap_caps_check_integrity_all(true));
  const size_t after = free_heap();
  MESSAGE("free heap before " << before << " B, after: " << after << " B");
  CHECK(after + 256 >= before);
}

namespace {
// Storage the test owns, so it can see what a timer writes into itself after
// its destructor ran.
alignas(
    espp::HighResolutionTimer) unsigned char g_canary_storage[sizeof(espp::HighResolutionTimer)];
std::atomic<bool> g_canary_destroyed{false};
constexpr unsigned char kPoison = 0xA5;
} // namespace

// A destructor called from the timer's own callback returns into
// HighResolutionTimer::handle_timer_callback(), which must then not touch the
// (destroyed) object (it used to clear callback_task_ / in_callback_ after the
// callback returned).
TEST_CASE(
    "a HighResolutionTimer destroyed by its own callback does not write to itself afterwards") {
  g_canary_destroyed = false;
  auto *timer = new (g_canary_storage) espp::HighResolutionTimer(hrt_config("hrt_canary", [] {
    // (captureless: the std::function holding this lambda is destroyed here)
    std::launder(reinterpret_cast<espp::HighResolutionTimer *>(g_canary_storage))
        ->~HighResolutionTimer();
    std::memset(g_canary_storage, kPoison, sizeof(g_canary_storage));
    g_canary_destroyed = true;
  }));
  REQUIRE(timer->oneshot(1000));
  REQUIRE(spin_until([] { return g_canary_destroyed.load(); }, 200'000));
  std::this_thread::sleep_for(20ms);
  size_t changed = 0;
  size_t first = 0;
  for (size_t i = 0; i < sizeof(g_canary_storage); i++) {
    if (g_canary_storage[i] != kPoison) {
      if (changed++ == 0)
        first = i;
    }
  }
  MESSAGE(changed << " of " << sizeof(g_canary_storage)
                  << " bytes of the destroyed timer were written after its destructor returned"
                  << (changed ? " (first at offset " + std::to_string(first) + ")" : ""));
  CHECK(changed == 0);
}

TEST_CASE("HighResolutionTimers can be created, run, stopped and destroyed repeatedly without "
          "leaking (#992)") {
  auto run_once = [](int i) {
    CallbackLog log;
    espp::HighResolutionTimer timer(hrt_config("hrt_loop", [&log] { log.record(); }));
    REQUIRE(timer.periodic(500));
    REQUIRE(spin_until([&log] { return log.calls >= 2; }, 100'000));
    if (i % 2)
      timer.stop(); // and the destructor stops a running one
  };
  run_once(0);
  std::this_thread::sleep_for(20ms);
  const size_t before = free_heap();
  for (int i = 0; i < 100; i++) {
    run_once(i);
  }
  std::this_thread::sleep_for(20ms); // esp_timer frees deleted timers in its task
  const size_t after = free_heap();
  MESSAGE("free heap before " << before << " B, after 100 more: " << after << " B");
  CHECK(after + 256 >= before);
}

TEST_CASE("a HighResolutionTimer's name is its own copy (#996)") {
  // esp_timer keeps the name pointer it is given (before #996 it was that of a
  // temporary std::string, freed as soon as the timer was created)
#if CONFIG_ESP_TIMER_PROFILING
  espp::HighResolutionTimer timer(hrt_config("hrt_named", [] {}));
  REQUIRE(timer.periodic(100'000));
  std::string garbage(64, 'x'); // reuse whatever was freed
  static char dump[4096];
  std::memset(dump, 0, sizeof(dump));
  FILE *stream = fmemopen(dump, sizeof(dump) - 1, "w");
  REQUIRE(stream != nullptr);
  esp_timer_dump(stream);
  std::fclose(stream);
  CHECK(std::strstr(dump, "hrt_named") != nullptr);
  timer.stop();
#else
  MESSAGE("esp_timer keeps the name only with CONFIG_ESP_TIMER_PROFILING: skipped");
#endif
}

namespace {
struct RaceState {
  std::atomic<bool> destroyed{false};
  std::atomic<int> calls{0};
  std::atomic<int> after_destroy{0};
};
RaceState g_race;
} // namespace

TEST_CASE("a HighResolutionTimer destroyed from the other core never calls back afterwards") {
  // The destructor runs on core 1 while the esp_timer task (core 0) calls back
  // every 100 us: no callback may start (or still run) once it has returned.
  g_race.calls = 0;
  g_race.after_destroy = 0;
  constexpr int kRounds = 300;
  auto destroy_loop = [] {
    for (int i = 0; i < kRounds; i++) {
      auto timer = std::make_unique<espp::HighResolutionTimer>(
          espp::HighResolutionTimer::Config{.name = "hrt_race", .callback = [] {
                                              g_race.calls++;
                                              esp_rom_delay_us(30);
                                              if (g_race.destroyed)
                                                g_race.after_destroy++;
                                            }});
      timer->periodic(100);
      esp_rom_delay_us(50 + (i * 37) % 250);
      timer.reset();
      g_race.destroyed = true;
      esp_rom_delay_us(150);
      g_race.destroyed = false;
    }
    return 0;
  };
  espp::task::run_on_core(destroy_loop, 1, 4096, 5, "hrt_race", true);
  MESSAGE(kRounds << " timers destroyed after " << g_race.calls.load() << " callbacks in all; "
                  << g_race.after_destroy.load() << " callbacks ran after a destructor returned");
  CHECK(g_race.calls > 0);
  CHECK(g_race.after_destroy == 0);
  std::this_thread::sleep_for(20ms);
  CHECK(heap_caps_check_integrity_all(true));
}

/////////////////////////////////////////////////////////////////////////////
// Timer (task based)
/////////////////////////////////////////////////////////////////////////////

TEST_CASE("an espp::Timer calls back at its period, after its delay") {
  CallbackLog log;
  const int64_t start = now_us();
  espp::Timer timer({.name = "timer_periodic",
                     .period = 20ms,
                     .delay = 50ms,
                     .callback =
                         [&log] {
                           log.record();
                           return false;
                         },
                     .stack_size_bytes = 4096});
  CHECK(timer.is_running());
  std::this_thread::sleep_for(250ms);
  const int calls = log.calls;
  const int64_t first = log.first_us - start;
  timer.stop();
  CHECK_FALSE(timer.is_running());
  // the first call after the delay, then one per period: (250 - 50) / 20 + 1
  MESSAGE("first callback after " << first << " us, " << calls << " callbacks in 250 ms");
  CHECK(first >= 50'000);
  CHECK(first < 65'000);
  CHECK(calls >= 9);
  CHECK(calls <= 12);
  std::this_thread::sleep_for(50ms);
  CHECK(log.calls == calls);
}

TEST_CASE("an espp::Timer stops when its callback returns true, or after one call with period 0") {
  CallbackLog stop_log;
  espp::Timer stops({.name = "timer_stops",
                     .period = 10ms,
                     .callback =
                         [&stop_log] {
                           stop_log.record();
                           return stop_log.calls >= 3;
                         },
                     .stack_size_bytes = 4096});
  CallbackLog once_log;
  espp::Timer once({.name = "timer_once",
                    .period = 0s,
                    .callback =
                        [&once_log] {
                          once_log.record();
                          return false;
                        },
                    .stack_size_bytes = 4096});
  std::this_thread::sleep_for(150ms);
  CHECK(stop_log.calls == 3);
  CHECK_FALSE(stops.is_running());
  CHECK(once_log.calls == 1);
  CHECK_FALSE(once.is_running());
  // and can be started again
  REQUIRE(once.start());
  std::this_thread::sleep_for(50ms);
  CHECK(once_log.calls == 2);
}

TEST_CASE("destroying an espp::Timer waits for its running callback") {
  struct State {
    std::atomic<bool> started{false};
    std::atomic<int64_t> finished_us{0};
  };
  auto state = std::make_unique<State>();
  State *s = state.get();
  auto timer =
      std::make_unique<espp::Timer>(espp::Timer::Config{.name = "timer_slow_cb",
                                                        .period = 10ms,
                                                        .callback =
                                                            [s] {
                                                              s->started = true;
                                                              std::this_thread::sleep_for(50ms);
                                                              s->finished_us = now_us();
                                                              return false;
                                                            },
                                                        .stack_size_bytes = 4096});
  REQUIRE(spin_until([s] { return s->started.load(); }, 200'000));
  const int64_t t0 = now_us();
  timer.reset();
  const int64_t destroyed_us = now_us();
  MESSAGE("the destructor took " << (destroyed_us - t0) << " us");
  CHECK(s->finished_us != 0);
  CHECK(s->finished_us <= destroyed_us);
}

TEST_CASE(
    "espp::Timers can be created, started, stopped and destroyed repeatedly without leaking") {
  auto run_once = [](int i) {
    CallbackLog log;
    espp::Timer timer({.name = "timer_loop",
                       .period = 10ms,
                       .callback =
                           [&log] {
                             log.record();
                             return false;
                           },
                       .auto_start = false,
                       .stack_size_bytes = 4096});
    REQUIRE(timer.start());
    REQUIRE(spin_until([&log] { return log.calls >= 1; }, 100'000));
    if (i % 2) {
      timer.stop();
      CHECK_FALSE(timer.is_running());
    }
  };
  run_once(0);
  std::this_thread::sleep_for(20ms);
  const size_t before = free_heap();
  for (int i = 0; i < 30; i++) {
    run_once(i);
  }
  std::this_thread::sleep_for(50ms); // let the idle task free deleted tasks
  const size_t after = free_heap();
  MESSAGE("free heap before " << before << " B, after 30 more: " << after << " B");
  CHECK(after + 256 >= before);
}
