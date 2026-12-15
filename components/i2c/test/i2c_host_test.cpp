// Host tests of the bus / device lifetimes of the i2c component's new API,
// against the fake ESP-IDF driver in fake_idf/ (which, like ESP-IDF, refuses
// to delete a bus with devices attached, and records any use of a deleted
// handle).

#include <doctest/doctest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <optional>
#include <system_error>
#include <thread>

#include "fake_i2c_master_state.hpp"
#include "i2c.hpp"
#include "i2c_master.hpp"

namespace {
struct FakeDriverFixture {
  FakeDriverFixture() { fake_i2c_master::reset(); }
  ~FakeDriverFixture() { fake_i2c_master::reset(); }
};

espp::I2cMasterBus::Config bus_config(int port = 0) {
  return {.port = port, .sda_io_num = 1, .scl_io_num = 2};
}

espp::I2cMasterDevice<uint8_t>::Config device_config(uint16_t address, bool auto_init = true) {
  return {.device_address = address, .auto_init = auto_init};
}
} // namespace

TEST_CASE_FIXTURE(FakeDriverFixture,
                  "deinit() detaches the devices still referenced, frees the bus and its port") {
  espp::I2cMasterBus bus(bus_config());
  std::error_code ec;
  REQUIRE(bus.init(ec));
  auto device = bus.add_device<uint8_t>(device_config(0x42), ec);
  REQUIRE(device);
  REQUIRE(device->initialized());
  CHECK(fake_i2c_master::live_devices() == 1);

  CHECK(bus.deinit(ec));
  CHECK_FALSE(ec);
  CHECK(bus.native_handle() == nullptr);
  CHECK(fake_i2c_master::live_buses() == 0);
  CHECK_FALSE(fake_i2c_master::port_claimed(0));
  CHECK_FALSE(device->initialized());

  // the detached device fails cleanly, without touching the deleted bus
  uint8_t byte = 0;
  CHECK_FALSE(device->write(&byte, 1, ec));
  CHECK(ec == std::errc::not_connected);
  CHECK_FALSE(device->init(ec));
  CHECK(ec == std::errc::not_connected);
  CHECK(fake_i2c_master::invalid_handle_uses() == 0);

  // and attaches to the bus again once it is initialized again
  REQUIRE(bus.init(ec));
  CHECK(device->init(ec));
  CHECK(device->write(&byte, 1, ec));
  CHECK(device->probe(ec));
  CHECK(fake_i2c_master::invalid_handle_uses() == 0);
}

TEST_CASE_FIXTURE(FakeDriverFixture, "a device outliving its bus never uses the deleted bus") {
  std::shared_ptr<espp::I2cMasterDevice<uint8_t>> attached;
  std::shared_ptr<espp::I2cMasterDevice<uint16_t>> never_attached;
  {
    espp::I2cMasterBus bus(bus_config());
    std::error_code ec;
    REQUIRE(bus.init(ec));
    attached = bus.add_device<uint8_t>(device_config(0x10), ec);
    REQUIRE(attached);
    never_attached = bus.add_device<uint16_t>({.device_address = 0x11, .auto_init = false}, ec);
    REQUIRE(never_attached);
    CHECK_FALSE(never_attached->initialized());
    CHECK_FALSE(never_attached->config().auto_init);
  }
  CHECK(fake_i2c_master::live_buses() == 0);
  CHECK(fake_i2c_master::live_devices() == 0);
  CHECK_FALSE(fake_i2c_master::port_claimed(0));

  std::error_code ec;
  CHECK_FALSE(attached->init(ec));
  CHECK(ec == std::errc::not_connected);
  CHECK_FALSE(never_attached->init(ec));
  CHECK(ec == std::errc::not_connected);
  attached.reset();
  never_attached.reset();
  CHECK(fake_i2c_master::invalid_handle_uses() == 0);

  // the port is free for a new bus
  espp::I2cMasterBus bus(bus_config());
  CHECK(bus.init(ec));
}

TEST_CASE_FIXTURE(FakeDriverFixture,
                  "a device destroyed before its bus is removed, and the bus is then freed") {
  espp::I2cMasterBus bus(bus_config());
  std::error_code ec;
  REQUIRE(bus.init(ec));
  for (uint16_t address = 0x20; address < 0x24; address++) {
    auto device = bus.add_device<uint8_t>(device_config(address), ec);
    REQUIRE(device);
  }
  CHECK(fake_i2c_master::live_devices() == 0);
  CHECK(bus.deinit(ec));
  CHECK(fake_i2c_master::live_buses() == 0);
  CHECK(fake_i2c_master::invalid_handle_uses() == 0);
}

TEST_CASE_FIXTURE(FakeDriverFixture,
                  "a device attached to the native handle keeps the bus initialized") {
  espp::I2cMasterBus bus(bus_config());
  std::error_code ec;
  REQUIRE(bus.init(ec));
  auto tracked = bus.add_device<uint8_t>(device_config(0x30), ec);
  REQUIRE(tracked);
  std::optional<espp::I2cMasterDevice<uint8_t>> untracked;
  untracked.emplace(bus.native_handle(), device_config(0x31));
  REQUIRE(untracked->initialized());

  CHECK_FALSE(bus.deinit(ec));
  CHECK(ec);
  // the bus is still usable, and the tracked device can attach again
  CHECK(bus.native_handle() != nullptr);
  CHECK(fake_i2c_master::port_claimed(0));
  CHECK(bus.probe(0x31, ec));
  CHECK_FALSE(tracked->initialized());
  CHECK(tracked->init(ec));

  untracked.reset(); // removes itself from the bus
  CHECK(bus.deinit(ec));
  CHECK_FALSE(ec);
  CHECK(fake_i2c_master::live_buses() == 0);
  CHECK(fake_i2c_master::invalid_handle_uses() == 0);
}

TEST_CASE_FIXTURE(FakeDriverFixture,
                  "I2c::deinit() frees the bus with devices attached, so init() works again") {
  espp::I2c i2c({.port = I2C_NUM_0, .sda_io_num = GPIO_NUM_1, .scl_io_num = GPIO_NUM_2});
  REQUIRE(i2c.initialized());
  std::error_code ec;
  auto device = i2c.add_device<uint8_t>(device_config(0x40), ec);
  REQUIRE(device);
  uint8_t byte = 0;
  REQUIRE(i2c.write(0x41, &byte, 1)); // creates a cached compatibility device
  CHECK(fake_i2c_master::live_devices() == 2);

  i2c.deinit(ec);
  CHECK_FALSE(ec);
  CHECK_FALSE(i2c.initialized());
  CHECK(fake_i2c_master::live_buses() == 0);
  CHECK_FALSE(fake_i2c_master::port_claimed(0));
  CHECK_FALSE(i2c.write(0x41, &byte, 1));

  i2c.init(ec);
  CHECK_FALSE(ec);
  CHECK(i2c.initialized());
  CHECK(i2c.write(0x41, &byte, 1));
  CHECK(device->init(ec));
  CHECK(device->write(&byte, 1, ec));
  CHECK(fake_i2c_master::invalid_handle_uses() == 0);
}

TEST_CASE_FIXTURE(FakeDriverFixture, "I2c::deinit() failing leaves the bus initialized") {
  espp::I2c i2c({.port = I2C_NUM_1, .sda_io_num = GPIO_NUM_1, .scl_io_num = GPIO_NUM_2});
  REQUIRE(i2c.initialized());
  std::optional<espp::I2cMasterDevice<uint8_t>> untracked;
  untracked.emplace(i2c.native_bus_handle(), device_config(0x50));
  REQUIRE(untracked->initialized());

  std::error_code ec;
  i2c.deinit(ec);
  CHECK(ec);
  CHECK(i2c.initialized());
  CHECK(fake_i2c_master::port_claimed(1));
  uint8_t byte = 0;
  CHECK(i2c.write(0x51, &byte, 1));

  untracked.reset();
  i2c.deinit(ec);
  CHECK_FALSE(ec);
  CHECK_FALSE(i2c.initialized());
  CHECK_FALSE(fake_i2c_master::port_claimed(1));
  CHECK(fake_i2c_master::invalid_handle_uses() == 0);
}

TEST_CASE_FIXTURE(FakeDriverFixture,
                  "a device that cannot be detached keeps the bus (also on ESP-IDF 5.4)") {
  for (bool idf_5_5 : {true, false}) {
    CAPTURE(idf_5_5);
    fake_i2c_master::reset();
    fake_i2c_master::set_del_bus_checks_devices(idf_5_5);
    espp::I2cMasterBus bus(bus_config());
    std::error_code ec;
    REQUIRE(bus.init(ec));
    auto device = bus.add_device<uint8_t>(device_config(0x60), ec);
    REQUIRE(device);

    fake_i2c_master::fail_next_rm_device(1);
    CHECK_FALSE(bus.deinit(ec));
    CHECK(ec);
    // the bus was not deleted under the device, which still works
    CHECK(bus.native_handle() != nullptr);
    CHECK(fake_i2c_master::live_buses() == 1);
    CHECK(device->initialized());
    uint8_t byte = 0;
    CHECK(device->write(&byte, 1, ec));

    CHECK(bus.deinit(ec));
    CHECK_FALSE(ec);
    CHECK_FALSE(device->initialized());
    CHECK(fake_i2c_master::live_buses() == 0);
    CHECK(fake_i2c_master::live_devices() == 0);
    device.reset();
    CHECK(fake_i2c_master::invalid_handle_uses() == 0);
  }
}

TEST_CASE_FIXTURE(FakeDriverFixture,
                  "the bus waits for a device being destroyed on another task to detach") {
  for (bool idf_5_5 : {true, false}) {
    CAPTURE(idf_5_5);
    fake_i2c_master::reset();
    fake_i2c_master::set_del_bus_checks_devices(idf_5_5);
    espp::I2cMasterBus bus(bus_config());
    std::error_code ec;
    REQUIRE(bus.init(ec));
    auto device = bus.add_device<uint8_t>(device_config(0x70), ec);
    REQUIRE(device);

    // hold the device's removal (by its destructor) in progress
    std::promise<void> removing;
    std::promise<void> release;
    auto release_future = release.get_future().share();
    std::atomic<bool> hooked{false};
    fake_i2c_master::set_rm_device_hook([&] {
      if (!hooked.exchange(true)) {
        removing.set_value();
        release_future.wait();
      }
    });
    std::thread destroyer([d = std::move(device)]() mutable { d.reset(); });
    removing.get_future().wait();

    // the bus can no longer reach the device (its last reference is gone)
    auto deinit_result = std::async(std::launch::async, [&] {
      std::error_code deinit_ec;
      bool ok = bus.deinit(deinit_ec);
      return ok && !deinit_ec;
    });
    CHECK(deinit_result.wait_for(std::chrono::milliseconds(100)) == std::future_status::timeout);
    release.set_value();
    destroyer.join();
    CHECK(deinit_result.get());
    fake_i2c_master::set_rm_device_hook(nullptr);

    CHECK(fake_i2c_master::live_buses() == 0);
    CHECK(fake_i2c_master::live_devices() == 0);
    CHECK(fake_i2c_master::invalid_handle_uses() == 0);
  }
}
