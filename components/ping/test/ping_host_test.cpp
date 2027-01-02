// Host tests for espp::Ping with a simulated esp_ping (fake_idf/ping/ping_sock.h):
// that a session ends when it is stopped, also if the object goes, and what it
// reports.
//
//   ./run_host_tests.sh ping

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <doctest/doctest.h>

#include "ping.hpp"

using namespace std::chrono_literals;
using espp::Ping;

// ---- the simulation ----
namespace {
struct Session {
  esp_ping_config_t config{};
  esp_ping_callbacks_t callbacks{};
  std::mutex mutex;
  std::condition_variable changed;
  bool notified{false};
  std::atomic<bool> initialized{true}, started{false};
  uint32_t transmitted{0}, received{0}, elapsed_ms{0}, size{0}, duration_ms{0};
  uint16_t sequence{0};
  uint8_t ttl{0};
};
std::atomic<int> tasks{0};       ///< of sessions that there are
std::atomic<int> calls{0};       ///< of any callback
std::vector<int> round_trips{1}; ///< in ms, one after the other, and -1 for no reply
std::atomic<uint32_t> last_count{0};

void task(Session *session) {
  while (true) {
    std::unique_lock<std::mutex> lock(session->mutex);
    if (!session->changed.wait_for(lock, 5ms, [&] { return session->notified; })) {
      if (!session->initialized)
        break;
      continue;
    }
    session->notified = false;
    lock.unlock();
    while (session->started &&
           (session->config.count == 0 || session->sequence < session->config.count)) {
      const int ms = round_trips[session->sequence % round_trips.size()];
      session->sequence++;
      session->transmitted++;
      std::this_thread::sleep_for(
          std::chrono::milliseconds(ms < 0 ? session->config.timeout_ms : ms));
      session->elapsed_ms = ms < 0 ? session->config.timeout_ms : ms;
      session->duration_ms += session->elapsed_ms;
      calls++;
      if (ms >= 0) {
        session->received++;
        session->ttl = 57;
        session->size = 64;
        session->callbacks.on_ping_success(session, session->callbacks.cb_args);
      } else {
        session->callbacks.on_ping_timeout(session, session->callbacks.cb_args);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(session->config.interval_ms));
    }
    calls++;
    session->callbacks.on_ping_end(session, session->callbacks.cb_args);
  }
  delete session;
  tasks--;
}
} // namespace

esp_err_t esp_ping_new_session(const esp_ping_config_t *config,
                               const esp_ping_callbacks_t *callbacks, esp_ping_handle_t *handle) {
  auto *session = new Session;
  session->config = *config;
  session->callbacks = *callbacks;
  last_count = config->count;
  tasks++;
  std::thread(task, session).detach();
  *handle = session;
  return ESP_OK;
}
esp_err_t esp_ping_delete_session(esp_ping_handle_t handle) {
  static_cast<Session *>(handle)->initialized = false;
  return ESP_OK;
}
esp_err_t esp_ping_start(esp_ping_handle_t handle) {
  auto *session = static_cast<Session *>(handle);
  std::lock_guard<std::mutex> lock(session->mutex);
  session->started = true;
  session->notified = true;
  session->changed.notify_all();
  return ESP_OK;
}
esp_err_t esp_ping_stop(esp_ping_handle_t handle) {
  static_cast<Session *>(handle)->started = false;
  return ESP_OK;
}
esp_err_t esp_ping_get_profile(esp_ping_handle_t handle, esp_ping_profile_t profile, void *data,
                               uint32_t size) {
  const auto *session = static_cast<const Session *>(handle);
  const auto copy = [&](const auto &value) {
    if (size < sizeof(value))
      return ESP_FAIL;
    std::memcpy(data, &value, sizeof(value));
    return ESP_OK;
  };
  switch (profile) {
  case ESP_PING_PROF_SEQNO:
    return copy(session->sequence);
  case ESP_PING_PROF_TTL:
    return copy(session->ttl);
  case ESP_PING_PROF_REQUEST:
    return copy(session->transmitted);
  case ESP_PING_PROF_REPLY:
    return copy(session->received);
  case ESP_PING_PROF_SIZE:
    return copy(session->size);
  case ESP_PING_PROF_TIMEGAP:
    return copy(session->elapsed_ms);
  case ESP_PING_PROF_DURATION:
    return copy(session->duration_ms);
  default:
    return ESP_FAIL;
  }
}

// ---- the tests ----
namespace {
Ping::SessionConfig session_of(uint32_t count, uint32_t interval_ms = 1) {
  return {
      .target_host = "192.168.1.1", .count = count, .interval_ms = interval_ms, .timeout_ms = 20};
}

// waits until it is so, for 10 s at the most
template <typename Condition> bool comes_true(const Condition &condition) {
  for (int i = 0; i < 10000 && !condition(); i++)
    std::this_thread::sleep_for(1ms);
  return condition();
}

bool all_tasks_gone() {
  return comes_true([] { return tasks == 0; });
}

// how long it takes, in ms
template <typename Function> int time(const Function &function) {
  const auto start = std::chrono::steady_clock::now();
  function();
  return static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
                              std::chrono::steady_clock::now() - start)
                              .count());
}
} // namespace

TEST_CASE("run() blocks until the end, and reports each reply and the statistics") {
  round_trips = {30, 2, -1, 4};
  {
    std::vector<uint32_t> sequence, ttl;
    int starts = 0, timeouts = 0, ends = 0;
    Ping::Stats at_end;
    Ping ping({.session = session_of(1),
               .callbacks = {.on_session_start = [&] { starts++; },
                             .on_reply =
                                 [&](uint32_t seq, uint32_t time_to_live, uint32_t, uint32_t) {
                                   sequence.push_back(seq);
                                   ttl.push_back(time_to_live);
                                 },
                             .on_timeout = [&] { timeouts++; },
                             .on_end =
                                 [&](const Ping::Stats &stats) {
                                   ends++;
                                   at_end = stats;
                                 }}});
    std::error_code ec;
    // with a configuration of its own: this waited for itself forever
    CHECK(ping.run(session_of(4), ec));
    CHECK(!ec);
    CHECK(!ping.is_running());
    const auto stats = ping.get_stats();
    CHECK(stats.transmitted == 4);
    CHECK(stats.received == 3);
    CHECK(stats.loss_pct == doctest::Approx(25));
    CHECK(stats.min_ms == 2);
    CHECK(stats.max_ms == 30);
    CHECK(stats.avg_ms == 12); // of 30, 2 and 4, and not the last one
    CHECK(at_end.avg_ms == 12);
    CHECK(sequence == std::vector<uint32_t>{1, 2, 4});
    CHECK(ttl == std::vector<uint32_t>{57, 57, 57});
    CHECK(starts == 1);
    CHECK(timeouts == 1);
    CHECK(ends == 1);
    CHECK(ping.run(ec)); // and again
    CHECK(ends == 2);
  }
  CHECK(all_tasks_gone());
  round_trips = {1};
}

TEST_CASE("a count of 0 goes on until stop(), which ends it at once") {
  std::atomic<int> replies{0}, ends{0};
  Ping ping({.session = session_of(0, 300),
             .callbacks = {.on_reply = [&](uint32_t, uint32_t, uint32_t, uint32_t) { replies++; },
                           .on_end = [&](const Ping::Stats &) { ends++; }}});
  std::error_code ec;
  CHECK(ping.run_async(ec));
  CHECK(last_count == 0);
  CHECK(ping.is_running());
  CHECK(!ping.run_async(ec)); // there is one already
  CHECK(ec == std::errc::device_or_resource_busy);
  CHECK(comes_true([&] { return replies == 1; }));
  // it is in the interval now, which it must not wait for
  CHECK(time([&] { ping.stop(); }) < 200);
  CHECK(!ping.is_running());
  CHECK(ends == 1);
  CHECK(ping.get_stats().received == 1);
  // another one can begin while the task of the first is still there
  CHECK(ping.run(session_of(2), ec));
  CHECK(replies == 3);
  CHECK(all_tasks_gone());
  CHECK(replies == 3); // nothing came from the first one any more
  CHECK(ends == 2);
  ping.stop(); // there is nothing to stop
  CHECK(ends == 2);
}

TEST_CASE("another task can stop a run()") {
  Ping ping({.session = session_of(0, 5)});
  std::thread other([&] {
    // (not after some time: a busy machine may need long for the second one)
    CHECK(comes_true([&] { return ping.get_stats().transmitted > 1; }));
    ping.stop();
  });
  std::error_code ec;
  CHECK(ping.run(ec));
  other.join();
  CHECK(ping.get_stats().transmitted > 1);
  CHECK(all_tasks_gone());
}

TEST_CASE("no callback comes after the object is gone") {
  for (int wait : {0, 1, 3, 10}) {
    for (int i = 0; i < 20; i++) {
      auto alive = std::make_unique<std::atomic<int>>(0); // what the callbacks use goes with it
      {
        Ping ping(
            {.session = session_of(i % 2 ? 0 : 3, 2),
             .callbacks = {.on_reply = [&](uint32_t, uint32_t, uint32_t, uint32_t) { (*alive)++; },
                           .on_end = [&](const Ping::Stats &) { (*alive)++; }}});
        std::error_code ec;
        CHECK(ping.run_async(ec));
        std::this_thread::sleep_for(std::chrono::milliseconds(wait));
      }
      CHECK(*alive > 0);
      alive.reset();
    }
  }
  CHECK(all_tasks_gone());
}

TEST_CASE("the callbacks can use the object, and stop it") {
  std::atomic<int> replies{0}, ends{0};
  Ping *self = nullptr;
  Ping::Config config{.session = session_of(0, 1)};
  config.callbacks.on_reply = [&](uint32_t, uint32_t, uint32_t, uint32_t) {
    CHECK(self->is_running());
    CHECK(self->get_count() == 0);
    if (++replies == 3)
      self->stop();
  };
  config.callbacks.on_end = [&](const Ping::Stats &stats) {
    ends++;
    CHECK(stats.received == 3);
    self->stop();
  };
  Ping ping(config);
  self = &ping;
  std::error_code ec;
  CHECK(ping.run(ec));
  CHECK(replies == 3);
  CHECK(ends == 1);
  CHECK(all_tasks_gone());

  // one that is stopped before it starts
  bool start = false;
  Ping never({.session = session_of(3),
              .callbacks = {.on_session_start = [&] { self->stop(); },
                            .on_end = [&](const Ping::Stats &) { start = true; }}});
  self = &never;
  CHECK(!never.run(ec));
  CHECK(ec == std::errc::operation_canceled);
  CHECK(!never.is_running());
  CHECK(!start);
  CHECK(all_tasks_gone());
}

TEST_CASE("nobody goes on while a callback that stops the session is running") {
  std::atomic<bool> in_end{false}, in_reply{false};
  Ping *self = nullptr;
  Ping::Config config{.session = session_of(0, 5)};
  config.callbacks.on_reply = [&](uint32_t, uint32_t, uint32_t, uint32_t) {
    in_reply = true;
    self->stop();
    std::this_thread::sleep_for(30ms);
    in_reply = false;
  };
  config.callbacks.on_end = [&](const Ping::Stats &) {
    in_end = true;
    std::this_thread::sleep_for(30ms);
    in_end = false;
  };
  auto ping = std::make_unique<Ping>(config);
  self = ping.get();
  std::error_code ec;
  SUBCASE("run()") { CHECK(ping->run(ec)); }
  SUBCASE("stop()") {
    CHECK(ping->run_async(ec));
    CHECK(comes_true([&] { return in_end == true; }));
    ping->stop();
  }
  SUBCASE("the destructor") {
    CHECK(ping->run_async(ec));
    CHECK(comes_true([&] { return in_end == true; }));
    ping.reset();
  }
  CHECK(!in_end);
  CHECK(!in_reply);
  CHECK(all_tasks_gone());
}

TEST_CASE("stop() waits for on_session_start, too, and the session does not start") {
  std::atomic<bool> in_start{false}, replied{false};
  Ping ping(
      {.session = session_of(0, 5),
       .callbacks = {.on_session_start =
                         [&] {
                           in_start = true;
                           std::this_thread::sleep_for(50ms);
                           in_start = false;
                         },
                     .on_reply = [&](uint32_t, uint32_t, uint32_t, uint32_t) { replied = true; }}});
  std::thread other([&] {
    std::error_code ec;
    CHECK(!ping.run(ec));
    CHECK(ec == std::errc::operation_canceled);
  });
  CHECK(comes_true([&] { return in_start == true; }));
  ping.stop();
  CHECK(!in_start);
  other.join();
  CHECK(!ping.is_running());
  CHECK(!replied);
  CHECK(all_tasks_gone());
}

TEST_CASE("a stop() before there is a session keeps it from starting") {
  // run() looks for the host first, and creates the session then
  int late = 0, cancelled = 0;
  for (int i = 0; i < 300; i++) {
    std::atomic<bool> stopped{false}, called_late{false};
    std::atomic<int> starts{0};
    Ping ping({.session = session_of(1), .callbacks = {.on_session_start = [&] {
                                           starts++;
                                           if (stopped)
                                             called_late = true;
                                         }}});
    std::thread other([&] {
      std::error_code ec;
      if (!ping.run(ec))
        cancelled++;
    });
    while (!ping.is_running() && !starts) {
    }
    ping.stop();
    stopped = true;
    other.join();
    late += called_late;
  }
  CHECK(late == 0);
  CHECK(cancelled > 0);
  CHECK(all_tasks_gone());
}

TEST_CASE("the task of a session goes when it has ended, and not only with the object") {
  std::atomic<int> ends{0};
  for (const bool stop : {false, true}) {
    Ping *self = nullptr;
    Ping ping({.session = session_of(2), .callbacks = {.on_end = [&](const Ping::Stats &) {
                                           if (stop)
                                             self->stop(); // there is nothing to stop
                                           ends++;
                                         }}});
    self = &ping;
    const int before = ends;
    std::error_code ec;
    CHECK(ping.run_async(ec));
    CHECK(comes_true([&] { return ends > before; }));
    CHECK(all_tasks_gone());
  }
}

TEST_CASE("the destructor waits for a callback of the session before the last one") {
  std::atomic<bool> first{true}, running{false};
  {
    Ping *self = nullptr;
    Ping ping({.session = session_of(0),
               .callbacks = {.on_reply = [&](uint32_t, uint32_t, uint32_t, uint32_t) {
                 if (!first)
                   return;
                 running = true;
                 self->stop();
                 first = false;
                 std::this_thread::sleep_for(50ms);
                 running = false;
               }}});
    self = &ping;
    std::error_code ec;
    CHECK(ping.run_async(ec));
    CHECK(comes_true([&] { return first == false; }));
    CHECK(ping.run(session_of(1), ec));
  }
  CHECK(!running);
  CHECK(all_tasks_gone());
}

TEST_CASE("a callback cannot go on with the next session behind a stop() or the destructor") {
  for (int i = 0; i < 200; i++) {
    std::atomic<int> sessions{1}, calls_after{0};
    std::atomic<bool> gone{false};
    Ping *self = nullptr;
    auto ping = std::make_unique<Ping>(
        Ping::Config{.session = session_of(0, 1),
                     .callbacks = {.on_reply = [&](uint32_t, uint32_t, uint32_t, uint32_t) {
                       if (gone) {
                         calls_after++;
                         return;
                       }
                       self->stop();
                       std::this_thread::sleep_for(std::chrono::microseconds(50));
                       std::error_code ec;
                       if (self->run_async(ec))
                         sessions++;
                     }}});
    self = ping.get();
    std::error_code ec;
    CHECK(ping->run_async(ec));
    CHECK(comes_true([&] { return sessions > 2; }));
    std::this_thread::sleep_for(std::chrono::microseconds(i * 7));
    if (i % 2) {
      ping.reset();
    } else {
      ping->stop();
    }
    gone = true;
    std::this_thread::sleep_for(3ms);
    CHECK(calls_after == 0);
    if (ping) {
      // (one that was being created meanwhile is given up)
      CHECK(comes_true([&] { return !ping->is_running(); }));
      CHECK(ping->run(session_of(1), ec)); // it can be used again
    }
  }
  CHECK(all_tasks_gone());
}

TEST_CASE("the object can go as soon as run() returns, also if that is because of a stop()") {
  for (int i = 0; i < 300; i++) {
    std::atomic<Ping *> current{nullptr};
    std::thread runner([&] {
      auto ping = std::make_unique<Ping>(Ping::Config{.session = session_of(0, 1)});
      std::error_code ec;
      current = ping.get();
      CHECK(ping->run(ec));
      ping.reset();
    });
    CHECK(comes_true([&] { return current != nullptr; }));
    while (current.load()->get_stats().received == 0) {
    }
    current.load()->stop();
    runner.join();
  }
  CHECK(all_tasks_gone());
}

TEST_CASE("run() waits for its own session, and not for the next one") {
  Ping ping({.session = session_of(0, 5)});
  std::atomic<bool> returned{false};
  std::thread other([&] {
    std::error_code ec;
    CHECK(ping.run(ec));
    returned = true;
  });
  CHECK(comes_true([&] { return ping.get_stats().received > 0; }));
  ping.stop();
  std::error_code ec;
  CHECK(ping.run_async(ec));
  CHECK(comes_true([&] { return returned == true; }));
  CHECK(ping.is_running());
  ping.stop();
  other.join();
  CHECK(all_tasks_gone());
}

TEST_CASE("a host that there is not is an error") {
  Ping ping({.session = {.target_host = ""}});
  std::error_code ec;
  ping.set_target_host("no such host.invalid");
  CHECK(!ping.run(ec));
  CHECK(ec == std::errc::host_unreachable);
  CHECK(!ping.is_running());
  CHECK(tasks == 0);
}
