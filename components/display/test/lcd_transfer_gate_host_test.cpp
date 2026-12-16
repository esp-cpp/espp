// Host-buildable unit tests for espp::LcdTransferGate. From the repository
// root:
//   ./run_host_tests.sh lcd_transfer_gate_host_test
//
// No ESP-IDF headers required: off target the gate waits on a condition
// variable instead of a FreeRTOS semaphore.

#include <atomic>
#include <chrono>
#include <future>
#include <thread>

#include <doctest/doctest.h>

#include "lcd_transfer_gate.hpp"

using namespace std::chrono_literals;
using espp::LcdTransferGate;
using FlushResult = espp::LcdTransferGate::FlushResult;

namespace {
// Counts the releases per context, like lv_display_flush_ready() on a display.
struct FakeDisplay {
  std::atomic<int> released{0};
};

void release(void *context) { static_cast<FakeDisplay *>(context)->released++; }

// Waits (bounded) until pred() holds.
template <typename Pred> bool eventually(Pred pred) {
  for (int i = 0; i < 400; i++) {
    if (pred()) {
      return true;
    }
    std::this_thread::sleep_for(5ms);
  }
  return pred();
}
} // namespace

TEST_CASE("an asynchronous flush stays in flight until its completion releases it") {
  LcdTransferGate gate(release);
  FakeDisplay lvgl;
  CHECK(gate.flush(&lvgl, [] { return true; }) == FlushResult::IN_FLIGHT);
  CHECK(gate.in_flight());
  CHECK(lvgl.released == 0);
  gate.complete(); // e.g. the DMA2D transfer-done ISR
  CHECK(lvgl.released == 1);
  CHECK(gate.wait_idle());
  CHECK_FALSE(gate.in_flight());
}

TEST_CASE("a synchronous transport releases the flush from inside the draw call") {
  LcdTransferGate gate(release);
  FakeDisplay lvgl;
  // e.g. the DPI CPU-copy path: on_color_trans_done runs inside draw_bitmap
  CHECK(gate.flush(&lvgl, [&] {
    gate.complete();
    return true;
  }) == FlushResult::IN_FLIGHT);
  CHECK(lvgl.released == 1);
  // the next operation consumes the completion without waiting
  CHECK(gate.draw_and_wait([&] {
    gate.complete();
    return true;
  }));
  CHECK(lvgl.released == 1);
  CHECK_FALSE(gate.in_flight());
}

TEST_CASE("a failed flush is released at once and leaves nothing in flight") {
  LcdTransferGate gate(release);
  FakeDisplay lvgl;
  CHECK(gate.flush(&lvgl, [] { return false; }) == FlushResult::RELEASED);
  CHECK(lvgl.released == 1);
  CHECK_FALSE(gate.in_flight());
  // a later completion of something else does not release it again
  CHECK(gate.draw_and_wait([&] {
    gate.complete();
    return true;
  }));
  CHECK(lvgl.released == 1);
}

TEST_CASE("an application draw's completion never releases LVGL's flush") {
  LcdTransferGate gate(release, 2s);
  FakeDisplay lvgl;
  REQUIRE(gate.flush(&lvgl, [] { return true; }) == FlushResult::IN_FLIGHT);

  // The application draws while LVGL's transfer is still in flight: its draw
  // must wait for that transfer, and its own completion must not release
  // LVGL (that was the bug: every completion released LVGL).
  std::atomic<bool> app_issued{false};
  auto app = std::async(std::launch::async, [&] {
    return gate.draw_and_wait([&] {
      app_issued = true;
      return true;
    });
  });
  std::this_thread::sleep_for(50ms);
  CHECK_FALSE(app_issued); // not stacked on top of LVGL's transfer
  CHECK(lvgl.released == 0);

  gate.complete(); // LVGL's transfer finished
  CHECK(lvgl.released == 1);
  REQUIRE(eventually([&] { return app_issued.load(); }));
  CHECK(app.wait_for(50ms) == std::future_status::timeout); // waits for its own completion

  gate.complete(); // the application's transfer finished
  CHECK(app.get());
  CHECK(lvgl.released == 1);
  CHECK_FALSE(gate.in_flight());
}

TEST_CASE("an LVGL flush issued during an application draw waits for it and is released once") {
  LcdTransferGate gate(release, 2s);
  FakeDisplay lvgl;
  std::atomic<bool> app_issued{false};
  auto app = std::async(std::launch::async, [&] {
    return gate.draw_and_wait([&] {
      app_issued = true;
      return true;
    });
  });
  REQUIRE(eventually([&] { return app_issued.load(); }));

  std::atomic<bool> flush_issued{false};
  auto flush = std::async(std::launch::async, [&] {
    return gate.flush(&lvgl, [&] {
      flush_issued = true;
      return true;
    });
  });
  std::this_thread::sleep_for(50ms);
  CHECK_FALSE(flush_issued);

  gate.complete(); // the application's transfer
  CHECK(app.get());
  CHECK(lvgl.released == 0);
  CHECK(flush.get() == FlushResult::IN_FLIGHT);
  CHECK(flush_issued);
  CHECK(lvgl.released == 0);

  gate.complete(); // LVGL's transfer
  CHECK(lvgl.released == 1);
}

TEST_CASE("a draw whose completion never comes times out and stays in flight") {
  LcdTransferGate gate(release, 30ms);
  FakeDisplay lvgl;
  CHECK_FALSE(gate.draw_and_wait([] { return true; }));
  CHECK(gate.in_flight());

  // A flush cannot be stacked on the wedged transfer: it is dropped and
  // released so LVGL keeps running.
  bool issued = false;
  CHECK(gate.flush(&lvgl, [&] {
    issued = true;
    return true;
  }) == FlushResult::DROPPED);
  CHECK_FALSE(issued);
  CHECK(lvgl.released == 1);

  // The late completion is consumed by the next operation, not attributed to
  // that operation's own transfer.
  gate.complete();
  CHECK(lvgl.released == 1);
  CHECK(gate.flush(&lvgl, [] { return true; }) == FlushResult::IN_FLIGHT);
  CHECK(lvgl.released == 1);
  gate.complete();
  CHECK(lvgl.released == 2);
}

TEST_CASE("a failed application draw returns false and leaves nothing in flight") {
  LcdTransferGate gate(release);
  CHECK_FALSE(gate.draw_and_wait([] { return false; }));
  CHECK_FALSE(gate.in_flight());
  CHECK(gate.wait_idle());
}

TEST_CASE("work done inside the issue function runs after the previous transfer completed") {
  // e.g. software rotation into a scratch buffer the previous DMA2D copy read
  LcdTransferGate gate(release, 2s);
  FakeDisplay lvgl;
  std::atomic<bool> previous_done{false};
  REQUIRE(gate.draw_and_wait([&] {
    gate.complete();
    return true;
  }) == true);
  REQUIRE(gate.flush(&lvgl, [] { return true; }) == FlushResult::IN_FLIGHT);

  std::atomic<bool> wrote_scratch_before_done{false};
  auto next = std::async(std::launch::async, [&] {
    return gate.flush(&lvgl, [&] {
      wrote_scratch_before_done = !previous_done.load();
      return true;
    });
  });
  std::this_thread::sleep_for(30ms);
  previous_done = true;
  gate.complete();
  CHECK(next.get() == FlushResult::IN_FLIGHT);
  CHECK_FALSE(wrote_scratch_before_done);
  gate.complete();
  CHECK(lvgl.released == 2);
}
