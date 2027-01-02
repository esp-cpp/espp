// Host tests for espp::St25dv against a fake I2C bus: the size of the memory.
//
//   ./run_host_tests.sh st25dv

#include <doctest/doctest.h>

#include "fake_i2c_bus.hpp"
#include "st25dv.hpp"

using espp::St25dv;

namespace {
struct Tag : St25dv {
  using St25dv::St25dv;
  uint32_t memory_size() const { return memory_size_bytes_; }
};
} // namespace

TEST_CASE("the size of the memory, which the tag gives as blocks less one of bytes less one") {
  struct Kind {
    uint16_t blocks;
    uint32_t bytes;
  };
  // data sheet, tables 79 and 81: 04K, 16K and 64K
  for (const auto &kind : {Kind{0x007F, 512}, Kind{0x01FF, 2048}, Kind{0x07FF, 8192}}) {
    espp::test::FakeI2cBus bus;
    bus.add_device(St25dv::DATA_ADDRESS, 2);
    auto &system = bus.add_device(St25dv::SYST_ADDRESS, 2);
    system.set_u8(0x0014, kind.blocks & 0xFF);
    system.set_u8(0x0015, kind.blocks >> 8);
    system.set_u8(0x0016, 3); // blocks of 4 bytes
    Tag tag({.write = bus.write_fn(),
             .read = bus.read_fn(),
             .log_level = espp::Logger::Verbosity::NONE});
    CHECK(tag.memory_size() == kind.bytes);
  }
}
