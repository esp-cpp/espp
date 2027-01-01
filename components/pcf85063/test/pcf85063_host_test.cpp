// Host tests for espp::Pcf85063 against a fake I2C bus: the fields of the timer
// clock and the clock output, and the interrupt of the timer (data sheet, tables
// 8 and 34).
//
//   ./run_host_tests.sh pcf85063

#include <system_error>

#include <doctest/doctest.h>

#include "fake_i2c_bus.hpp"
#include "pcf85063.hpp"

using espp::Pcf85063;

TEST_CASE("the timer clock and the clock output can be changed again and again") {
  espp::test::FakeI2cBus bus;
  auto &chip = bus.add_device(Pcf85063::DEFAULT_ADDRESS);
  constexpr uint8_t CONTROL_2 = 0x01, TIMER_MODE = 0x11;
  Pcf85063 rtc(
      {.write = bus.write_fn(), .read = bus.read_fn(), .log_level = espp::Logger::Verbosity::NONE});
  std::error_code ec;
  using Clock = Pcf85063::TimerSourceClock;
  chip.set_u8(TIMER_MODE, 0b00011100); // after a reset TCF is 3; and the timer is on
  for (auto clock :
       {Clock::FREQ_1_HZ, Clock::FREQ_4096_HZ, Clock::FREQ_1_60_HZ, Clock::FREQ_64_HZ}) {
    CHECK(rtc.set_timer_clock(clock, ec));
    CHECK((chip.u8(TIMER_MODE) >> 3 & 0b11) == static_cast<int>(clock));
    CHECK((chip.u8(TIMER_MODE) & 0b111) == 0b100); // still on, and no interrupt
  }
  using Output = Pcf85063::ClockOutFrequency;
  chip.set_u8(CONTROL_2, 0b10000000); // an interrupt of the alarm is on
  for (auto output :
       {Output::FREQ_1024_HZ, Output::FREQ_4096_HZ, Output::DISABLED, Output::FREQ_32768_HZ}) {
    CHECK(rtc.set_clock_out_frequency(output, ec));
    CHECK((chip.u8(CONTROL_2) & 0b111) == static_cast<int>(output));
    CHECK((chip.u8(CONTROL_2) & 0b11111000) == 0b10000000);
  }
}

TEST_CASE("the timer has a flag and an interrupt, which the other settings keep") {
  espp::test::FakeI2cBus bus;
  auto &chip = bus.add_device(Pcf85063::DEFAULT_ADDRESS);
  constexpr uint8_t CONTROL_2 = 0x01, TIMER_VALUE = 0x10, TIMER_MODE = 0x11;
  chip.set_u8(TIMER_MODE, 0b00011000); // after a reset
  chip.set_u8(CONTROL_2, 0);
  Pcf85063 rtc(
      {.write = bus.write_fn(), .read = bus.read_fn(), .log_level = espp::Logger::Verbosity::NONE});
  std::error_code ec;
  // wake up every 5 minutes
  CHECK(rtc.set_timer_clock(Pcf85063::TimerSourceClock::FREQ_1_60_HZ, ec));
  CHECK(rtc.set_timer_value(5, ec));
  CHECK(rtc.enable_timer_interrupt(true, false, ec));
  CHECK(rtc.enable_timer(true, ec));
  CHECK(chip.u8(TIMER_VALUE) == 5);
  CHECK(chip.u8(TIMER_MODE) == 0b00011110);
  CHECK(rtc.enable_timer_interrupt(true, true, ec));
  CHECK(chip.u8(TIMER_MODE) == 0b00011111);
  CHECK(rtc.set_timer_clock(Pcf85063::TimerSourceClock::FREQ_1_HZ, ec));
  CHECK(chip.u8(TIMER_MODE) == 0b00010111);
  CHECK(rtc.enable_timer_interrupt(false, false, ec));
  CHECK(chip.u8(TIMER_MODE) == 0b00010100);

  CHECK(!rtc.is_timer_expired(ec));
  chip.set_u8(CONTROL_2, 0b11001111); // it has expired, and the alarm is there too
  CHECK(rtc.is_timer_expired(ec));
  CHECK(rtc.clear_timer_flag(ec));
  CHECK(chip.u8(CONTROL_2) == 0b11000111);
  CHECK(!rtc.is_timer_expired(ec));
  CHECK(rtc.is_alarm_triggered(ec));
}
