// Host tests for espp::RunQueue: the order of the functions, starting it again,
// and that a function is queued until it is done.
//
//   ./run_host_tests.sh runqueue

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <doctest/doctest.h>

#include "runqueue.hpp"

using namespace std::chrono_literals;
using espp::RunQueue;

namespace {
RunQueue::Config config(bool auto_start) {
  return {.auto_start = auto_start, .task_config = {.name = "runqueue"}};
}

// waits until it is so, for 10 s at the most
template <typename Condition> bool comes_true(const Condition &condition) {
  for (int i = 0; i < 10000 && !condition(); i++)
    std::this_thread::sleep_for(1ms);
  return condition();
}
} // namespace

TEST_CASE("the highest priority runs first, and equal ones in the order they were added") {
  RunQueue queue(config(false));
  std::mutex mutex;
  std::string order;
  const auto add = [&](char name, RunQueue::Priority priority) {
    return queue.add_function(
        [&, name]() {
          std::lock_guard<std::mutex> lock(mutex);
          order += name;
        },
        priority);
  };
  const auto a = add('a', 1);
  add('b', 1);
  const auto c = add('c', 5);
  add('d', 1);
  add('e', 5);
  const auto f = add('f', RunQueue::MIN_PRIORITY);
  CHECK(queue.queue_size() == 6);
  // the last one is the next to run
  const auto ids = queue.get_queued_ids();
  REQUIRE(ids.size() == 6);
  CHECK(ids.back() == c);
  CHECK(ids.front() == f);
  CHECK(queue.remove_function(a));
  CHECK(!queue.remove_function(a));
  queue.start();
  CHECK(comes_true([&] {
    std::lock_guard<std::mutex> lock(mutex);
    return order.size() == 5;
  }));
  std::lock_guard<std::mutex> lock(mutex);
  CHECK(order == "cebdf");
}

TEST_CASE("it can be stopped and started again") {
  RunQueue queue(config(true));
  std::atomic<int> count{0};
  for (int i = 1; i <= 3; i++) {
    queue.add_function([&]() { count++; });
    CHECK(comes_true([&] { return count == i; }));
    queue.stop();
    CHECK(!queue.is_running());
    queue.start();
    std::this_thread::sleep_for(50ms); // it has nothing to do, and must not end for that
    CHECK(queue.is_running());
  }
  // what is added while it does not run waits for it
  queue.stop();
  queue.add_function([&]() { count++; });
  std::this_thread::sleep_for(20ms);
  CHECK(count == 3);
  queue.start();
  CHECK(comes_true([&] { return count == 4; }));
  // stopping one that never ran is no reason for it to end later
  RunQueue later(config(false));
  later.stop();
  later.start();
  std::this_thread::sleep_for(50ms);
  CHECK(later.is_running());
}

TEST_CASE("a function of the queue can stop it, and it can be started while that one runs") {
  RunQueue queue(config(true));
  std::atomic<int> count{0};
  for (int i = 1; i <= 5; i++) {
    std::atomic<bool> stopped{false};
    queue.add_function([&]() {
      queue.stop();
      queue.start(); // it cannot do this: nothing happens
      stopped = true;
      std::this_thread::sleep_for(20ms);
    });
    while (!stopped) {
    }
    CHECK(!queue.is_running());
    queue.start(); // waits for that function
    queue.add_function([&]() { count++; });
    CHECK(comes_true([&] { return count == i; }));
    CHECK(queue.is_running());
  }
}

TEST_CASE("no other function runs after one that stops the queue, until it is started") {
  RunQueue queue(config(false));
  std::atomic<int> count{0};
  std::atomic<bool> stopped{false};
  queue.add_function([&]() {
    queue.stop();
    stopped = true;
  });
  for (int i = 0; i < 5; i++)
    queue.add_function([&]() { count++; });
  queue.start();
  CHECK(comes_true([&] { return stopped == true; }));
  std::this_thread::sleep_for(50ms);
  CHECK(count == 0);
  CHECK(!queue.is_running());
  CHECK(queue.queue_size() == 5);
  queue.start();
  CHECK(comes_true([&] { return count == 5; }));
}

TEST_CASE("what a function has captured can use the queue when it goes") {
  struct Captured {
    RunQueue &queue;
    bool stop;
    std::atomic<int> &gone;
    ~Captured() {
      queue.queue_size();
      queue.is_running();
      if (stop)
        queue.stop();
      gone++;
    }
  };
  std::atomic<int> gone{0};
  RunQueue queue(config(false));
  const auto add = [&](bool stop) {
    auto captured = std::make_shared<Captured>(queue, stop, gone);
    return queue.add_function([captured]() {});
  };
  add(false);
  const auto id = add(false);
  CHECK(queue.remove_function(id));
  CHECK(gone == 1);
  queue.clear_queue();
  CHECK(gone == 2);
  for (int i = 0; i < 100; i++) {
    queue.start();
    add(true); // stops it from within
    queue.stop();
    queue.clear_queue();
    CHECK(gone == 3 + i);
  }
}

TEST_CASE("what it has captured by value can use the queue too, and is not copied to run") {
  // captured by value: the function in the queue has one of its own
  static std::atomic<int> copies, runs; // (so that it is small)
  copies = runs = 0;
  struct Captured {
    RunQueue &queue;
    explicit Captured(RunQueue &q)
        : queue(q) {}
    // (noexcept, as some std::function copy it for a move then)
    Captured(const Captured &other) noexcept
        : queue(other.queue) {
      queue.queue_size();
      copies++;
    }
    Captured &operator=(const Captured &) = delete;
    ~Captured() {
      queue.queue_size();
      queue.is_running();
    }
  };
  RunQueue queue(config(false));
  const RunQueue::Function function = [captured = Captured(queue)]() { runs++; };
  const auto id = queue.add_function(function);
  CHECK(queue.remove_function(id));
  queue.add_function(function);
  queue.clear_queue();
  for (int i = 0; i < 10; i++)
    queue.add_function(function);
  const int before = copies;
  queue.start();
  CHECK(comes_true([&] { return runs == 10; }));
  queue.stop();
  CHECK(copies == before);
}

TEST_CASE("it can be started or stopped at any moment of a function that stops it") {
  for (int i = 0; i < 2000; i++) {
    std::atomic<bool> begun{false}, done{false}, next{false};
    RunQueue queue(config(true));
    queue.add_function([&]() {
      begun = true;
      queue.stop();
      for (int k = 0; k < i % 7 * 100; k++)
        std::atomic_signal_fence(std::memory_order_seq_cst);
      done = true;
    });
    while (i % 2 ? !begun : queue.is_running()) {
    }
    if (i % 3 == 0) {
      queue.stop(); // it waits for the function too
      CHECK(done);
    } else if (i % 3 == 1) {
      queue.add_function([&]() { next = true; });
      // (the first ones may come before the stop() of the function)
      CHECK(comes_true([&] {
        queue.start();
        return next == true;
      }));
      CHECK(done);
    }
    // else the destructor waits for it
  }
}

TEST_CASE("several tasks can start and stop it") {
  RunQueue queue(config(true));
  for (int i = 0; i < 300; i++) {
    std::thread stop([&] { queue.stop(); }), start([&] { queue.start(); });
    std::thread both([&] {
      queue.stop();
      queue.start();
    });
    stop.join();
    start.join();
    both.join();
  }
  queue.stop();
  queue.start();
  std::atomic<bool> done{false};
  queue.add_function([&]() { done = true; });
  CHECK(comes_true([&] { return done == true; }));
}

TEST_CASE("a function counts as queued until it is done") {
  RunQueue queue(config(true));
  int early = 0;
  for (int i = 0; i < 2000; i++) {
    std::atomic<bool> done{false};
    const auto id = queue.add_function([&]() { done = true; });
    while (queue.is_function_queued(id)) {
    }
    early += !done;
    // (it refers to `done`, which is about to go)
    while (!done) {
    }
  }
  CHECK(early == 0);
}
