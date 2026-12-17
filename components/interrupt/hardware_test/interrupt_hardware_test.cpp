// Hardware tests of espp::Interrupt on the pins set in
// components/interrupt/hardware_test/Kconfig. Nothing needs to be wired: each
// pin is set to input + output and driven by the test, and the GPIO interrupt
// fires on the pin's own output. See test/hardware/README.md.
#include <doctest/doctest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>

#include <driver/gpio.h>
#include <esp_heap_caps.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>

#include "interrupt.hpp"

using namespace std::chrono_literals;

namespace {

constexpr int kGpio = CONFIG_ESPP_HW_TEST_INTERRUPT_GPIO;
constexpr int kGpio2 = CONFIG_ESPP_HW_TEST_INTERRUPT_GPIO_2;
constexpr bool kHasGpio2 = kGpio2 >= 0;

size_t free_heap() { return heap_caps_get_free_size(MALLOC_CAP_DEFAULT); }

int64_t now_us() { return esp_timer_get_time(); }

// What a pin's callback saw. Outlives the Interrupt objects in every test, so a
// callback that ran after its Interrupt is gone would still be counted.
struct Counter {
  std::atomic<int> events{0};
  std::atomic<int> active{0};
  std::atomic<int> wrong_pin{0};
  int gpio;
  explicit Counter(int gpio)
      : gpio(gpio) {}
};

espp::Interrupt::PinConfig
pin_config(Counter &counter, espp::Interrupt::Type type = espp::Interrupt::Type::ANY_EDGE) {
  return {.gpio_num = counter.gpio,
          .callback =
              [&counter](const espp::Interrupt::Event &event) {
                counter.events++;
                if (event.active)
                  counter.active++;
                if (event.gpio_num != counter.gpio)
                  counter.wrong_pin++;
              },
          .active_level = espp::Interrupt::ActiveLevel::HIGH,
          .interrupt_type = type,
          // the pin rests low (and does not float) while it is only an input
          .pulldown_enabled = true};
}

espp::Interrupt::Config interrupt_config(std::vector<espp::Interrupt::PinConfig> pins) {
  return {.interrupts = std::move(pins),
          .event_queue_size = 32,
          // above the test task, so each event is handled before the next edge
          .task_config = {.name = "hw_test_intr", .stack_size_bytes = 4096, .priority = 5}};
}

// The Interrupt configures its pins as inputs: add the output (low, like the
// pull-down, so no edge) to drive them from software.
void drive(int gpio) {
  const auto pin = static_cast<gpio_num_t>(gpio);
  gpio_set_level(pin, 0);
  gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT);
}

// `n` pulses (2 n edges, n rising), each level held `hold_us`.
void pulse(int gpio, int n, uint32_t hold_us = 500) {
  const auto pin = static_cast<gpio_num_t>(gpio);
  for (int i = 0; i < n; i++) {
    gpio_set_level(pin, 1);
    esp_rom_delay_us(hold_us);
    gpio_set_level(pin, 0);
    esp_rom_delay_us(hold_us);
  }
}

// Wait until `counter` saw `events` events (or 200 ms passed), then a little
// longer, so an extra event would be counted too.
int settle(const Counter &counter, int events) {
  const int64_t deadline = now_us() + 200'000;
  while (counter.events < events && now_us() < deadline) {
    std::this_thread::sleep_for(1ms);
  }
  std::this_thread::sleep_for(20ms);
  return counter.events;
}

// Back to a plain input, but pulled down: gpio_reset_pin() enables the
// pull-up, and the next Interrupt (which pulls the pin down with its interrupt
// already enabled) would see the slow fall as one or more edges.
void reset_pin(int gpio) {
  const auto pin = static_cast<gpio_num_t>(gpio);
  gpio_reset_pin(pin);
  gpio_set_pull_mode(pin, GPIO_PULLDOWN_ONLY);
  std::this_thread::sleep_for(2ms);
}

} // namespace

TEST_CASE("an Interrupt sees every edge of a pin driven by software") {
  Counter any(kGpio);
  {
    espp::Interrupt interrupt(interrupt_config({pin_config(any)}));
    drive(kGpio);
    std::this_thread::sleep_for(10ms);
    REQUIRE(any.events == 0);
    pulse(kGpio, 20);
    CHECK(settle(any, 40) == 40);
    CHECK(any.active == 20); // the rising edges (read while the pin is still high)
    CHECK(any.wrong_pin == 0);

    // the active state of the pin
    gpio_set_level(static_cast<gpio_num_t>(kGpio), 1);
    CHECK(settle(any, 41) == 41);
    auto states = interrupt.get_active_states();
    REQUIRE(states.size() == 1);
    CHECK(states[0].first == kGpio);
    CHECK(states[0].second);
    CHECK(interrupt.is_active(pin_config(any)));
    gpio_set_level(static_cast<gpio_num_t>(kGpio), 0);
    CHECK(settle(any, 42) == 42);
    CHECK_FALSE(interrupt.is_active(pin_config(any)));
  }
  reset_pin(kGpio);

  Counter rising(kGpio);
  {
    espp::Interrupt interrupt(
        interrupt_config({pin_config(rising, espp::Interrupt::Type::RISING_EDGE)}));
    drive(kGpio);
    std::this_thread::sleep_for(10ms);
    pulse(kGpio, 20);
    CHECK(settle(rising, 20) == 20);
    CHECK(rising.active == 20);
  }
  reset_pin(kGpio);
}

TEST_CASE("once an Interrupt is destroyed, its pin's interrupt no longer reaches it (#992)") {
  Counter counter(kGpio);
  {
    espp::Interrupt interrupt(interrupt_config({pin_config(counter)}));
    drive(kGpio);
    std::this_thread::sleep_for(10ms);
    pulse(kGpio, 5);
    REQUIRE(settle(counter, 10) == 10);
  }
  // the pin is still an output with its interrupt type set: toggling it does
  // nothing (the destructor disabled the interrupt)
  pulse(kGpio, 5);
  std::this_thread::sleep_for(20ms);
  CHECK(counter.events == 10);

  // and its ISR handler is gone too: before #992, enabling the pin's
  // interrupt again ran the old handler with its deleted arguments and queue
  gpio_set_intr_type(static_cast<gpio_num_t>(kGpio), GPIO_INTR_ANYEDGE);
  gpio_intr_enable(static_cast<gpio_num_t>(kGpio));
  pulse(kGpio, 5);
  std::this_thread::sleep_for(20ms);
  gpio_intr_disable(static_cast<gpio_num_t>(kGpio));
  CHECK(counter.events == 10);
  CHECK(heap_caps_check_integrity_all(true));
  reset_pin(kGpio);

  // a new Interrupt on the pin works as the first one did
  Counter again(kGpio);
  {
    espp::Interrupt interrupt(interrupt_config({pin_config(again)}));
    drive(kGpio);
    std::this_thread::sleep_for(10ms);
    pulse(kGpio, 5);
    CHECK(settle(again, 10) == 10);
  }
  CHECK(counter.events == 10);
  reset_pin(kGpio);
}

TEST_CASE("pins can be added to and removed from a running Interrupt") {
  Counter first(kGpio);
  Counter second(kHasGpio2 ? kGpio2 : kGpio);
  {
    espp::Interrupt interrupt(interrupt_config({}));
    interrupt.add_interrupt(pin_config(first));
    drive(kGpio);
    std::this_thread::sleep_for(10ms);
    pulse(kGpio, 5);
    CHECK(settle(first, 10) == 10);

    if (kHasGpio2) {
      interrupt.add_interrupt(pin_config(second));
      drive(kGpio2);
      std::this_thread::sleep_for(10ms);
      pulse(kGpio2, 3);
      CHECK(settle(second, 6) == 6);
      CHECK(first.events == 10);
    }

    // removed: its edges are not seen, the other pin's still are
    interrupt.remove_interrupt(kGpio);
    pulse(kGpio, 5);
    std::this_thread::sleep_for(20ms);
    CHECK(first.events == 10);
    if (kHasGpio2) {
      pulse(kGpio2, 3);
      CHECK(settle(second, 12) == 12);
      CHECK(interrupt.get_active_states().size() == 1);
    } else {
      CHECK(interrupt.get_active_states().empty());
    }

    // removing a pin it does not have is refused cleanly
    interrupt.remove_interrupt(kGpio);

    // added again
    interrupt.add_interrupt(pin_config(first));
    drive(kGpio);
    std::this_thread::sleep_for(10ms);
    pulse(kGpio, 5);
    CHECK(settle(first, 20) == 20);
    CHECK(first.wrong_pin == 0);
    CHECK(second.wrong_pin == 0);
  }
  reset_pin(kGpio);
  if (kHasGpio2)
    reset_pin(kGpio2);
}

TEST_CASE("two Interrupts on different pins each see only their own pin") {
  if (!kHasGpio2) {
    MESSAGE("no second pin (CONFIG_ESPP_HW_TEST_INTERRUPT_GPIO_2 = -1): skipped");
    return;
  }
  Counter a(kGpio);
  Counter b(kGpio2);
  {
    auto interrupt_a = std::make_unique<espp::Interrupt>(interrupt_config({pin_config(a)}));
    espp::Interrupt interrupt_b(interrupt_config({pin_config(b)}));
    drive(kGpio);
    drive(kGpio2);
    std::this_thread::sleep_for(10ms);
    pulse(kGpio, 3);
    CHECK(settle(a, 6) == 6);
    pulse(kGpio2, 4);
    CHECK(settle(b, 8) == 8);
    CHECK(a.events == 6);

    // destroying one leaves the other's pin working
    interrupt_a.reset();
    pulse(kGpio, 3);
    pulse(kGpio2, 4);
    CHECK(settle(b, 16) == 16);
    CHECK(a.events == 6);
    CHECK(a.wrong_pin == 0);
    CHECK(b.wrong_pin == 0);
  }
  reset_pin(kGpio);
  reset_pin(kGpio2);
}

TEST_CASE("Interrupts can be created, used and destroyed repeatedly without leaking (#992)") {
  auto run_once = [] {
    Counter counter(kGpio);
    {
      espp::Interrupt interrupt(interrupt_config({pin_config(counter)}));
      drive(kGpio);
      pulse(kGpio, 2, 200);
      REQUIRE(settle(counter, 4) == 4);
    }
    // after the destructor: nothing reaches the (still alive) counter
    pulse(kGpio, 2, 200);
    CHECK(counter.events == 4);
    reset_pin(kGpio);
  };
  run_once();
  std::this_thread::sleep_for(20ms);
  const size_t before = free_heap();
  for (int i = 0; i < 20; i++) {
    run_once();
  }
  std::this_thread::sleep_for(50ms); // let the idle task free deleted tasks
  const size_t after = free_heap();
  MESSAGE("free heap before " << before << " B, after 20 more: " << after << " B");
  CHECK(after + 256 >= before);
  CHECK(heap_caps_check_integrity_all(true));
}
