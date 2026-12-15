// Hardware tests of espp::Rmt and espp::RmtEncoder, transmitting on
// CONFIG_ESPP_HW_TEST_RMT_GPIO (components/rmt/hardware_test/Kconfig). See
// test/hardware/README.md.
#include <doctest/doctest.h>

#include <algorithm>
#include <atomic>
#include <iterator>
#include <memory>
#include <thread>

#include <esp_heap_caps.h>
#include <esp_timer.h>

#include "rmt.hpp"
#include "rmt_encoder.hpp"

namespace {

constexpr size_t kResolutionHz = 10'000'000;

size_t free_heap() { return heap_caps_get_free_size(MALLOC_CAP_DEFAULT); }

// A bytes-only encoder (WS2812 bit timing); counts how often its `del` runs.
std::unique_ptr<espp::RmtEncoder> make_encoder(std::atomic<int> *deletes = nullptr) {
  return std::make_unique<espp::RmtEncoder>(espp::RmtEncoder::Config{
      .bytes_encoder_config = espp::RmtEncoder::ws2812_10mhz_bytes_encoder_config,
      .encode = [](rmt_channel_handle_t channel, rmt_encoder_t *, rmt_encoder_t *bytes_encoder,
                   const void *data, size_t size, rmt_encode_state_t *state) -> size_t {
        return bytes_encoder->encode(bytes_encoder, channel, data, size, state);
      },
      .del = [deletes](rmt_encoder_t *) -> esp_err_t {
        if (deletes)
          (*deletes)++;
        return ESP_OK;
      },
      .reset = [](rmt_encoder_t *) -> esp_err_t { return ESP_OK; },
  });
}

espp::Rmt::Config rmt_config(int gpio = CONFIG_ESPP_HW_TEST_RMT_GPIO) {
  return {
      .gpio_num = gpio, .resolution_hz = kResolutionHz, .log_level = espp::Logger::Verbosity::WARN};
}

} // namespace

TEST_CASE("an encoder's del runs exactly once when it is destroyed (#990)") {
  std::atomic<int> deletes{0};
  {
    auto encoder = make_encoder(&deletes);
    REQUIRE(encoder->handle() != nullptr);
  }
  CHECK(deletes == 1);

  // also when the Rmt that owns it is destroyed, or replaces it
  deletes = 0;
  {
    espp::Rmt rmt(rmt_config());
    rmt.set_encoder(make_encoder(&deletes));
    rmt.set_encoder(make_encoder(&deletes)); // the first one goes
    CHECK(deletes == 1);
  }
  CHECK(deletes == 2);
}

TEST_CASE("an Rmt with its encoder can be created, used and destroyed repeatedly without leaking") {
  const uint8_t data[3] = {0, 0, 0};
  auto cycle = [&]() {
    espp::Rmt rmt(rmt_config());
    rmt.set_encoder(make_encoder());
    REQUIRE(rmt.transmit(data, sizeof(data)));
  };
  cycle(); // the first one may allocate driver state that stays
  const size_t before = free_heap();
  for (int i = 0; i < 50; i++) {
    cycle();
  }
  const size_t after = free_heap();
  MESSAGE("free heap before " << before << " B, after 50 more: " << after << " B");
  CHECK(after + 256 >= before);
}

TEST_CASE("transmit() returns only once the data has been sent") {
  espp::Rmt rmt(rmt_config());
  rmt.set_encoder(make_encoder());
  uint8_t data[64] = {};
  REQUIRE(rmt.transmit(data, sizeof(data))); // warm up
  const int64_t start = esp_timer_get_time();
  REQUIRE(rmt.transmit(data, sizeof(data)));
  const int64_t took = esp_timer_get_time() - start;
  // 8 bits of 1.2 us per byte
  const int64_t on_wire_us = sizeof(data) * 8 * 12 / 10;
  MESSAGE("transmit() of " << sizeof(data) << " bytes took " << took << " us; on the wire "
                           << on_wire_us << " us");
  CHECK(took >= on_wire_us * 9 / 10);
}

TEST_CASE("a stack buffer can go out of scope right after transmit()") {
  espp::Rmt rmt(rmt_config());
  rmt.set_encoder(make_encoder());
  for (int i = 0; i < 20; i++) {
    uint8_t data[32];
    std::fill(std::begin(data), std::end(data), static_cast<uint8_t>(i));
    REQUIRE(rmt.transmit(data, sizeof(data)));
    // (data is reused / goes out of scope here)
  }
}

TEST_CASE("transmit() refuses without an encoder or a channel") {
  const uint8_t data[3] = {};
  {
    espp::Rmt rmt(rmt_config());
    CHECK_FALSE(rmt.transmit(data, sizeof(data))); // no encoder
    rmt.set_encoder(nullptr);
    CHECK_FALSE(rmt.transmit(data, sizeof(data)));
  }
  {
    // an invalid pin: the channel is not created, and destroying it is safe
    espp::Rmt rmt(rmt_config(-1));
    rmt.set_encoder(make_encoder());
    CHECK_FALSE(rmt.transmit(data, sizeof(data)));
  }
}

TEST_CASE("transmit() from several threads at once is serialized") {
  espp::Rmt rmt(rmt_config());
  rmt.set_encoder(make_encoder());
  constexpr int kThreads = 3;
  constexpr int kTransmits = 100;
  std::atomic<int> sent{0};
  auto sender = [&](uint8_t value) {
    uint8_t data[16];
    std::fill(std::begin(data), std::end(data), value);
    for (int i = 0; i < kTransmits; i++) {
      if (rmt.transmit(data, sizeof(data)))
        sent++;
    }
  };
  // (a transmission started while another thread waited for its own could
  // leave that thread waiting forever: this test case would then hang)
  std::thread threads[kThreads];
  for (int t = 0; t < kThreads; t++) {
    threads[t] = std::thread(sender, static_cast<uint8_t>(0x10 * (t + 1)));
  }
  for (auto &thread : threads) {
    thread.join();
  }
  CHECK(sent == kThreads * kTransmits);
}
