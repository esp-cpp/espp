#pragma once

// A fake I2C bus for host tests of drivers built on espp::BasePeripheral.
//
// Each device on the bus is a register map: a register address holds the
// bytes that device returns for it (one byte for an 8-bit register, two for a
// 16-bit one, ...). A write sends the register address then, optionally, data
// for that register (and the ones after it); a read returns the bytes of the
// last addressed register, then of the following registers. That covers both
// byte-wide sensors with auto-increment and devices with 16-bit registers.
//
//   espp::test::FakeI2cBus bus;
//   auto &dev = bus.add_device(0x40);
//   dev.set_u16(0xFE, 0x5449);                 // what the driver will read
//   espp::Ina226 ina({.device_address = 0x40,
//                     .probe = bus.probe_fn(),
//                     .write = bus.write_fn(),
//                     .read_register = bus.read_register_fn()});
//   CHECK(dev.u16(0x05) == 512);               // what the driver wrote
//   CHECK(bus.transactions().size() == 7);     // and how it talked to it
//
// Hooks model behaviour: on_read runs before a register is read (e.g. to
// update a measurement), on_write after it is written (e.g. a reset bit).
// fail_next() makes the next transactions fail like a NACK.
//
// Thread safe: every call takes the bus's lock (hooks run under it).

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <span>
#include <stdexcept>
#include <vector>

namespace espp::test {

class FakeI2cDevice {
public:
  /// @param address The device's 7-bit I2C address.
  /// @param register_address_bytes How many bytes a register address takes
  ///        on the wire (1 for most devices, 2 for e.g. EEPROMs).
  /// @param big_endian_register_address Byte order of a multi-byte register
  ///        address (BasePeripheral's default is big-endian).
  explicit FakeI2cDevice(uint8_t address, size_t register_address_bytes = 1,
                         bool big_endian_register_address = true)
      : address_(address)
      , register_address_bytes_(register_address_bytes)
      , big_endian_register_address_(big_endian_register_address) {}

  uint8_t address() const { return address_; }

  /// The register's bytes, as on the wire. Empty if it was never set.
  std::vector<uint8_t> bytes(uint32_t reg) const {
    auto it = registers_.find(reg);
    return it == registers_.end() ? std::vector<uint8_t>{} : it->second;
  }
  void set_bytes(uint32_t reg, std::vector<uint8_t> value) { registers_[reg] = std::move(value); }
  bool has(uint32_t reg) const { return registers_.contains(reg); }

  uint8_t u8(uint32_t reg) const {
    auto b = bytes(reg);
    return b.empty() ? 0 : b[0];
  }
  void set_u8(uint32_t reg, uint8_t value) { registers_[reg] = {value}; }

  /// A 16-bit register (big-endian on the wire unless told otherwise).
  uint16_t u16(uint32_t reg, bool big_endian = true) const {
    auto b = bytes(reg);
    if (b.size() < 2) {
      return b.empty() ? 0 : b[0];
    }
    return big_endian ? static_cast<uint16_t>(b[0] << 8 | b[1])
                      : static_cast<uint16_t>(b[1] << 8 | b[0]);
  }
  void set_u16(uint32_t reg, uint16_t value, bool big_endian = true) {
    const auto hi = static_cast<uint8_t>(value >> 8);
    const auto lo = static_cast<uint8_t>(value & 0xFF);
    registers_[reg] = big_endian ? std::vector<uint8_t>{hi, lo} : std::vector<uint8_t>{lo, hi};
  }

  /// Called before a register's bytes are read (e.g. to update a reading).
  std::function<void(FakeI2cDevice &, uint32_t reg)> on_read;
  /// Called after a register is written, with the bytes written to it.
  std::function<void(FakeI2cDevice &, uint32_t reg, std::span<const uint8_t>)> on_write;

  /// The register the next read starts at (set by the last write).
  uint32_t pointer() const { return pointer_; }

private:
  friend class FakeI2cBus;

  void handle_write(std::span<const uint8_t> data) {
    if (data.size() < register_address_bytes_) {
      // too short to hold a register address: the device ignores it
      return;
    }
    uint32_t reg = 0;
    for (size_t i = 0; i < register_address_bytes_; ++i) {
      const size_t byte = big_endian_register_address_ ? i : register_address_bytes_ - 1 - i;
      reg = reg << 8 | data[byte];
    }
    pointer_ = reg;
    auto payload = data.subspan(register_address_bytes_);
    // Data fills the addressed register, then the next ones (each taking as
    // many bytes as it already holds; a new register takes the rest).
    while (!payload.empty()) {
      auto it = registers_.find(reg);
      const size_t width = it == registers_.end() || it->second.empty()
                               ? payload.size()
                               : std::min(it->second.size(), payload.size());
      registers_[reg].assign(payload.begin(), payload.begin() + width);
      if (on_write) {
        on_write(*this, reg, payload.first(width));
      }
      payload = payload.subspan(width);
      ++reg;
    }
  }

  void handle_read(std::span<uint8_t> out) {
    uint32_t reg = pointer_;
    size_t filled = 0;
    while (filled < out.size()) {
      if (on_read) {
        on_read(*this, reg);
      }
      auto it = registers_.find(reg);
      if (it == registers_.end() || it->second.empty()) {
        // an unset register reads as one zero byte
        out[filled++] = 0;
      } else {
        for (uint8_t b : it->second) {
          if (filled == out.size()) {
            break;
          }
          out[filled++] = b;
        }
      }
      ++reg;
    }
  }

  uint8_t address_;
  size_t register_address_bytes_;
  bool big_endian_register_address_;
  uint32_t pointer_{0};
  std::map<uint32_t, std::vector<uint8_t>> registers_;
};

class FakeI2cBus {
public:
  /// One call the driver made on the bus.
  struct Transaction {
    enum class Kind { Probe, Write, Read, WriteThenRead, ReadRegister };
    Kind kind{Kind::Write};
    uint8_t address{0};
    std::vector<uint8_t> written; ///< bytes written (incl. the register address)
    size_t read_length{0};        ///< bytes requested
    bool ok{true};                ///< false if the bus failed it (NACK)
  };

  /// Add a device (see FakeI2cDevice). Throws if the address is taken.
  FakeI2cDevice &add_device(uint8_t address, size_t register_address_bytes = 1,
                            bool big_endian_register_address = true) {
    std::lock_guard<std::recursive_mutex> lk(m_);
    if (devices_.contains(address)) {
      throw std::invalid_argument("FakeI2cBus: address already in use");
    }
    return devices_
        .try_emplace(address, address, register_address_bytes, big_endian_register_address)
        .first->second;
  }

  /// The device at address. Throws if there is none.
  FakeI2cDevice &device(uint8_t address) {
    std::lock_guard<std::recursive_mutex> lk(m_);
    return devices_.at(address);
  }

  /// Make the next `count` transactions fail, as if the device NACKed.
  void fail_next(size_t count = 1) {
    std::lock_guard<std::recursive_mutex> lk(m_);
    fail_next_ += count;
  }

  /// Every transaction so far, oldest first.
  std::vector<Transaction> transactions() const {
    std::lock_guard<std::recursive_mutex> lk(m_);
    return log_;
  }
  void clear_transactions() {
    std::lock_guard<std::recursive_mutex> lk(m_);
    log_.clear();
  }

  // The bus operations, with BasePeripheral's signatures (UseAddress = true).

  bool probe(uint8_t address) {
    std::lock_guard<std::recursive_mutex> lk(m_);
    return record({Transaction::Kind::Probe, address, {}, 0}, [&](FakeI2cDevice &) {});
  }

  bool write(uint8_t address, const uint8_t *data, size_t length) {
    std::lock_guard<std::recursive_mutex> lk(m_);
    std::span<const uint8_t> in(data, length);
    return record({Transaction::Kind::Write, address, {in.begin(), in.end()}, 0},
                  [&](FakeI2cDevice &d) { d.handle_write(in); });
  }

  bool read(uint8_t address, uint8_t *data, size_t length) {
    std::lock_guard<std::recursive_mutex> lk(m_);
    return record({Transaction::Kind::Read, address, {}, length}, [&](FakeI2cDevice &d) {
      d.handle_read({data, length});
    });
  }

  bool write_then_read(uint8_t address, const uint8_t *write_data, size_t write_length,
                       uint8_t *read_data, size_t read_length) {
    std::lock_guard<std::recursive_mutex> lk(m_);
    std::span<const uint8_t> in(write_data, write_length);
    return record({Transaction::Kind::WriteThenRead, address, {in.begin(), in.end()}, read_length},
                  [&](FakeI2cDevice &d) {
                    d.handle_write(in);
                    d.handle_read({read_data, read_length});
                  });
  }

  /// A register read for an 8-bit register address.
  bool read_register(uint8_t address, uint8_t reg, uint8_t *data, size_t length) {
    std::lock_guard<std::recursive_mutex> lk(m_);
    return record({Transaction::Kind::ReadRegister, address, {reg}, length}, [&](FakeI2cDevice &d) {
      const uint8_t r[] = {reg};
      d.handle_write(r);
      d.handle_read({data, length});
    });
  }

  // std::function adapters to put in a driver's Config.

  auto probe_fn() {
    return [this](uint8_t address) { return probe(address); };
  }
  auto write_fn() {
    return [this](uint8_t address, const uint8_t *data, size_t length) {
      return write(address, data, length);
    };
  }
  auto read_fn() {
    return [this](uint8_t address, uint8_t *data, size_t length) {
      return read(address, data, length);
    };
  }
  auto write_then_read_fn() {
    return [this](uint8_t address, const uint8_t *w, size_t wl, uint8_t *r, size_t rl) {
      return write_then_read(address, w, wl, r, rl);
    };
  }
  auto read_register_fn() {
    return [this](uint8_t address, uint8_t reg, uint8_t *data, size_t length) {
      return read_register(address, reg, data, length);
    };
  }

private:
  template <typename Op> bool record(Transaction t, Op &&op) {
    auto it = devices_.find(t.address);
    if (fail_next_ > 0) {
      --fail_next_;
      t.ok = false;
    } else if (it == devices_.end()) {
      t.ok = false; // nothing at that address: NACK
    } else {
      op(it->second);
    }
    log_.push_back(t);
    return t.ok;
  }

  mutable std::recursive_mutex m_;
  std::map<uint8_t, FakeI2cDevice> devices_;
  std::vector<Transaction> log_;
  size_t fail_next_{0};
};

} // namespace espp::test
