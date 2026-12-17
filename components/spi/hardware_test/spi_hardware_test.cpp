// Hardware tests of espp::Spi device/bus teardown with transactions still
// queued (#997). Transmit-only on a spare SPI host: the clock and data pins
// (CONFIG_ESPP_HW_TEST_SPI_SCLK_GPIO / _MOSI_GPIO) need nothing attached. See
// test/hardware/README.md.
#include <doctest/doctest.h>

#include <chrono>
#include <cstring>
#include <memory>
#include <vector>

#include <esp_heap_caps.h>
#include <esp_timer.h>

#include "spi.hpp"

using namespace std::chrono_literals;

namespace {

#if CONFIG_IDF_TARGET_ESP32
constexpr spi_host_device_t kHost = HSPI_HOST;
#else
constexpr spi_host_device_t kHost = SPI3_HOST;
#endif
constexpr auto kSclk = static_cast<gpio_num_t>(CONFIG_ESPP_HW_TEST_SPI_SCLK_GPIO);
constexpr auto kMosi = static_cast<gpio_num_t>(CONFIG_ESPP_HW_TEST_SPI_MOSI_GPIO);

// 4 KiB at 1 MHz: about 33 ms per transaction
constexpr size_t kBytes = 4096;
constexpr int kClockHz = 1'000'000;
constexpr int kQueue = 4;

int64_t now_us() { return esp_timer_get_time(); }

espp::Spi::Config bus_config() {
  return {.host = kHost,
          .sclk_io_num = kSclk,
          .mosi_io_num = kMosi,
          .max_transfer_sz = static_cast<int>(kBytes),
          .log_level = espp::Logger::Verbosity::WARN};
}

espp::Spi::DeviceConfig device_config() {
  return {.clock_speed_hz = kClockHz, .queue_size = kQueue};
}

// kQueue DMA-capable buffers, and a transaction for each
struct Batch {
  std::vector<uint8_t *> buffers;
  std::vector<spi_transaction_t> transactions;
  Batch()
      : buffers(kQueue)
      , transactions(kQueue) {
    for (int i = 0; i < kQueue; i++) {
      buffers[i] = static_cast<uint8_t *>(heap_caps_malloc(kBytes, MALLOC_CAP_DMA));
      REQUIRE(buffers[i] != nullptr);
      std::memset(buffers[i], 0xA5 ^ i, kBytes);
      std::memset(&transactions[i], 0, sizeof(spi_transaction_t));
      transactions[i].length = kBytes * 8;
      transactions[i].tx_buffer = buffers[i];
    }
  }
  ~Batch() {
    for (auto *b : buffers)
      heap_caps_free(b);
  }
  void queue(espp::Spi::Device &device) {
    for (auto &t : transactions) {
      std::error_code ec;
      REQUIRE(device.queue_transaction(t, portMAX_DELAY, ec));
    }
  }
};

} // namespace

TEST_CASE("remove_device waits for the transactions still queued, then removes the device "
          "(#997)") {
  espp::Spi bus(bus_config());
  REQUIRE(bus.initialized());
  std::error_code ec;
  auto device = bus.add_device(device_config(), ec);
  REQUIRE(device != nullptr);

  auto batch = std::make_unique<Batch>();
  const int64_t t0 = now_us();
  batch->queue(*device);
  device->remove_device(ec);
  const int64_t took = now_us() - t0;
  MESSAGE("remove_device with " << kQueue << " x " << kBytes << " bytes queued took " << took
                                << " us");
  CHECK_FALSE(ec);
  CHECK_FALSE(device->initialized());
  // it waited for them (about kQueue x 33 ms), and not much longer
  CHECK(took > 100'000);
  CHECK(took < 400'000);
  // the buffers can be freed now; heap poisoning would catch a late DMA read
  // of a freed buffer only indirectly, but nothing may still be queued
  batch.reset();
  CHECK(heap_caps_check_integrity_all(true));

  // a device can be added again, and the bus deinitialized
  auto again = bus.add_device(device_config(), ec);
  REQUIRE(again != nullptr);
  again->remove_device(ec);
  CHECK_FALSE(ec);
  bus.deinit(ec);
  CHECK_FALSE(ec);
}

TEST_CASE("destroying a device with transactions queued waits for them (#997)") {
  espp::Spi bus(bus_config());
  REQUIRE(bus.initialized());
  std::error_code ec;
  auto device = bus.add_device(device_config(), ec);
  REQUIRE(device != nullptr);
  auto batch = std::make_unique<Batch>();
  const int64_t t0 = now_us();
  batch->queue(*device);
  device.reset();
  const int64_t took = now_us() - t0;
  MESSAGE("destroying the device with transactions queued took " << took << " us");
  CHECK(took > 100'000);
  CHECK(took < 400'000);
  batch.reset();
  CHECK(heap_caps_check_integrity_all(true));
  bus.deinit(ec);
  CHECK_FALSE(ec);
}

TEST_CASE("deinitializing the bus with a device that has transactions queued (#997)") {
  auto bus = std::make_unique<espp::Spi>(bus_config());
  REQUIRE(bus->initialized());
  std::error_code ec;
  auto device = bus->add_device(device_config(), ec);
  REQUIRE(device != nullptr);
  auto batch = std::make_unique<Batch>();
  batch->queue(*device);
  const int64_t t0 = now_us();
  bus->deinit(ec);
  const int64_t took = now_us() - t0;
  MESSAGE("bus deinit with a device's transactions queued: " << (ec ? ec.message() : "ok")
                                                             << " after " << took << " us");
  if (!ec) {
    // the bus removed the device first, waiting for its transactions
    CHECK_FALSE(bus->initialized());
    CHECK_FALSE(device->initialized());
    CHECK(took > 100'000);
  } else {
    // refused while the device is attached: the bus stays usable
    CHECK(bus->initialized());
    device->remove_device(ec);
    CHECK_FALSE(ec);
    bus->deinit(ec);
    CHECK_FALSE(ec);
  }
  batch.reset();
  CHECK(heap_caps_check_integrity_all(true));
  // the device (outliving the bus) is destroyed cleanly
  device.reset();
  bus.reset();
}

TEST_CASE("devices can be added, used and removed repeatedly without leaking (#997)") {
  espp::Spi bus(bus_config());
  REQUIRE(bus.initialized());
  std::error_code ec;
  const size_t heap0 = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  for (int i = 0; i < 20; i++) {
    auto device = bus.add_device(device_config(), ec);
    REQUIRE(device != nullptr);
    std::vector<uint8_t> data(64, static_cast<uint8_t>(i));
    CHECK(device->write(data, {}, ec));
    Batch batch;
    batch.queue(*device);
    device->remove_device(ec);
    CHECK_FALSE(ec);
  }
  const size_t heap1 = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  MESSAGE("internal heap " << heap0 << " -> " << heap1);
  CHECK(heap1 + 512 >= heap0);
  bus.deinit(ec);
  CHECK_FALSE(ec);
}
