// Hardware tests of espp::Led (LEDC PWM with hardware fades) on the pins set in
// components/led/hardware_test/Kconfig. Nothing needs to be wired: each pin's
// input is enabled and read back to measure the PWM duty cycle and frequency
// the LEDC drives on it. See test/hardware/README.md.
#include <doctest/doctest.h>

#include <soc/soc_caps.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>
#include <type_traits>
#include <vector>

#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_heap_caps.h>
#include <esp_private/esp_gpio_reserve.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>

#include "led.hpp"

using namespace std::chrono_literals;

// #992: each channel's fade-end interrupt holds one of the Led's semaphores, so
// a Led can be neither copied nor moved
static_assert(!std::is_copy_constructible_v<espp::Led>);
static_assert(!std::is_copy_assignable_v<espp::Led>);
static_assert(!std::is_move_constructible_v<espp::Led>);
static_assert(!std::is_move_assignable_v<espp::Led>);

namespace {

constexpr int kGpio = CONFIG_ESPP_HW_TEST_LED_GPIO;
constexpr int kGpio2 = CONFIG_ESPP_HW_TEST_LED_GPIO_2;
constexpr bool kHasGpio2 = kGpio2 >= 0;
constexpr size_t kFrequencyHz = 5000;

size_t free_heap() { return heap_caps_get_free_size(MALLOC_CAP_DEFAULT); }

int64_t now_us() { return esp_timer_get_time(); }

template <typename F> bool spin_until(F done, int64_t timeout_us) {
  const int64_t deadline = now_us() + timeout_us;
  while (!done()) {
    if (now_us() > deadline)
      return false;
    esp_rom_delay_us(50);
  }
  return true;
}

espp::Led::ChannelConfig channel(int gpio, ledc_channel_t ch, ledc_timer_t timer = LEDC_TIMER_0,
                                 float duty = 0) {
  return {.gpio = static_cast<size_t>(gpio), .channel = ch, .timer = timer, .duty = duty};
}

// On chips where every LEDC timer shares one clock source (ESP32-C6 / H2 / P4
// ...), LEDC_AUTO_CLK can pick different sources for timers at different
// frequencies, and the second timer then fails to configure ("timer clock
// conflict"). Give every timer the same source there; chips with a clock mux
// per timer (ESP32-S3 ...) keep the default.
#if SOC_LEDC_SUPPORT_PLL_DIV_CLOCK
constexpr ledc_clk_cfg_t kClock = LEDC_USE_PLL_DIV_CLK;
#else
constexpr ledc_clk_cfg_t kClock = LEDC_AUTO_CLK;
#endif

espp::Led::Config led_config(const std::vector<espp::Led::ChannelConfig> &channels,
                             ledc_timer_t timer = LEDC_TIMER_0,
                             size_t frequency_hz = kFrequencyHz) {
  return {.timer = timer,
          .frequency_hz = frequency_hz,
          .channels = channels,
          .duty_resolution = LEDC_TIMER_13_BIT,
          .clock_config = kClock};
}

// Read the LEDC output back through the pin's own input.
void watch(int gpio) { gpio_input_enable(static_cast<gpio_num_t>(gpio)); }

// Leave the channels' pins as found: LEDC output off, pins reset (which also
// releases the LEDC's reservation of them).
void release(const std::vector<espp::Led::ChannelConfig> &channels) {
  for (const auto &c : channels) {
    ledc_stop(c.speed_mode, c.channel, 0);
    gpio_reset_pin(static_cast<gpio_num_t>(c.gpio));
  }
}

struct Pwm {
  float duty_percent;
  float frequency_hz;
};

// Sample the pin for `window_us`: the fraction of samples that read high, and
// the number of rising edges per second.
Pwm measure(int gpio, int64_t window_us = 20'000) {
  const auto pin = static_cast<gpio_num_t>(gpio);
  int64_t high = 0;
  int64_t total = 0;
  int rising = 0;
  int last = gpio_get_level(pin);
  const int64_t start = now_us();
  const int64_t end = start + window_us;
  int64_t t = start;
  while (t < end) {
    const int level = gpio_get_level(pin);
    high += level;
    total++;
    if (level && !last)
      rising++;
    last = level;
    t = now_us();
  }
  return {100.0f * high / total, rising * 1e6f / (t - start)};
}

// Wait for the LEDC duty register to take a new duty (at the next PWM period).
void settle() { std::this_thread::sleep_for(5ms); }

} // namespace

TEST_CASE("set_duty: get_duty and the PWM on the pin follow it") {
  const std::vector<espp::Led::ChannelConfig> channels{channel(kGpio, LEDC_CHANNEL_0)};
  {
    espp::Led led(led_config(channels));
    watch(kGpio);
    auto frequency = led.get_frequency(LEDC_CHANNEL_0);
    REQUIRE(frequency.has_value());
    CHECK(std::abs(static_cast<float>(*frequency) - kFrequencyHz) <= kFrequencyHz * 0.01f);

    for (float duty : {0.0f, 10.0f, 25.0f, 50.0f, 75.0f, 90.0f, 100.0f}) {
      REQUIRE(led.set_duty(LEDC_CHANNEL_0, duty));
      settle();
      auto read = led.get_duty(LEDC_CHANNEL_0);
      REQUIRE(read.has_value());
      CHECK(std::abs(*read - duty) < 0.1f);
      const auto pwm = measure(kGpio);
      MESSAGE("duty " << duty << " %: get_duty " << *read << " %, on the pin " << pwm.duty_percent
                      << " % at " << pwm.frequency_hz << " Hz");
      CHECK(std::abs(pwm.duty_percent - duty) < 3.0f);
      if (duty > 0.0f && duty < 100.0f) {
        CHECK(std::abs(pwm.frequency_hz - kFrequencyHz) < kFrequencyHz * 0.03f);
      }
    }

    // out of range is clamped
    REQUIRE(led.set_duty(LEDC_CHANNEL_0, 150.0f));
    settle();
    CHECK(std::abs(*led.get_duty(LEDC_CHANNEL_0) - 100.0f) < 0.1f);
    REQUIRE(led.set_duty(LEDC_CHANNEL_0, -10.0f));
    settle();
    CHECK(*led.get_duty(LEDC_CHANNEL_0) == 0.0f);
    CHECK(measure(kGpio).duty_percent == 0.0f);

    // a channel the Led does not have is refused
    CHECK_FALSE(led.set_duty(LEDC_CHANNEL_7, 50.0f));
    CHECK_FALSE(led.get_duty(LEDC_CHANNEL_7).has_value());
    CHECK_FALSE(led.get_frequency(LEDC_CHANNEL_7).has_value());
    CHECK_FALSE(led.set_frequency(LEDC_CHANNEL_7, 1000));
    CHECK_FALSE(led.set_pwm(LEDC_CHANNEL_7, 1000, 50.0f));
    CHECK_FALSE(led.set_fade_with_time(LEDC_CHANNEL_7, 50.0f, 10));
    CHECK_FALSE(led.can_change(LEDC_CHANNEL_7));
  }
  release(channels);
}

TEST_CASE("set_frequency / set_pwm change the PWM frequency on the pin") {
  const std::vector<espp::Led::ChannelConfig> channels{
      channel(kGpio, LEDC_CHANNEL_0, LEDC_TIMER_0, 50.0f)};
  {
    espp::Led led(led_config(channels));
    watch(kGpio);
    for (size_t f : {1000, 2000, 5000}) {
      REQUIRE(led.set_frequency(LEDC_CHANNEL_0, f));
      settle();
      CHECK(std::abs(static_cast<float>(*led.get_frequency(LEDC_CHANNEL_0)) - f) <= f * 0.01f);
      const auto pwm = measure(kGpio, 50'000);
      MESSAGE(f << " Hz: on the pin " << pwm.frequency_hz << " Hz, duty " << pwm.duty_percent
                << " %");
      CHECK(std::abs(pwm.frequency_hz - f) < f * 0.03f);
      CHECK(std::abs(pwm.duty_percent - 50.0f) < 3.0f);
    }
    REQUIRE(led.set_pwm(LEDC_CHANNEL_0, 2500, 25.0f));
    settle();
    const auto pwm = measure(kGpio, 50'000);
    MESSAGE("set_pwm(2500 Hz, 25 %): on the pin " << pwm.frequency_hz << " Hz, duty "
                                                  << pwm.duty_percent << " %");
    CHECK(std::abs(pwm.frequency_hz - 2500.0f) < 2500.0f * 0.03f);
    CHECK(std::abs(pwm.duty_percent - 25.0f) < 3.0f);
    REQUIRE(led.set_duty(LEDC_CHANNEL_0, 0.0f));
  }
  release(channels);
}

TEST_CASE("a fade takes about its time, changes the PWM on the pin, and set_duty waits for it") {
  const std::vector<espp::Led::ChannelConfig> channels{channel(kGpio, LEDC_CHANNEL_0)};
  {
    espp::Led led(led_config(channels));
    watch(kGpio);
    CHECK(led.can_change(LEDC_CHANNEL_0));

    // up, timed
    const int64_t t0 = now_us();
    REQUIRE(led.set_fade_with_time(LEDC_CHANNEL_0, 100.0f, 200));
    CHECK_FALSE(led.can_change(LEDC_CHANNEL_0));
    REQUIRE(spin_until([&led] { return led.can_change(LEDC_CHANNEL_0); }, 1'000'000));
    const int64_t took = now_us() - t0;
    MESSAGE("a 200 ms fade ended after " << took << " us");
    CHECK(took >= 150'000);
    CHECK(took <= 260'000);
    settle();
    CHECK(std::abs(*led.get_duty(LEDC_CHANNEL_0) - 100.0f) < 0.1f);

    // down: half way, the pin is at about half duty; set_duty blocks until the
    // fade has ended, then applies
    const int64_t t1 = now_us();
    REQUIRE(led.set_fade_with_time(LEDC_CHANNEL_0, 0.0f, 200));
    std::this_thread::sleep_for(90ms);
    const auto halfway = measure(kGpio, 20'000);
    MESSAGE("half way through a fade from 100 % to 0 %: " << halfway.duty_percent << " %");
    CHECK(halfway.duty_percent > 15.0f);
    CHECK(halfway.duty_percent < 85.0f);
    const int64_t t2 = now_us();
    REQUIRE(led.set_duty(LEDC_CHANNEL_0, 30.0f));
    const int64_t t3 = now_us();
    MESSAGE("set_duty during the fade waited " << (t3 - t2) << " us; the fade took " << (t3 - t1)
                                               << " us");
    CHECK(t3 - t2 >= 40'000);
    CHECK(t3 - t1 >= 150'000);
    settle();
    CHECK(std::abs(*led.get_duty(LEDC_CHANNEL_0) - 30.0f) < 0.1f);
    CHECK(std::abs(measure(kGpio).duty_percent - 30.0f) < 3.0f);
  }
  release(channels);
}

TEST_CASE("two channels of one Led are set and fade independently") {
  if (!kHasGpio2) {
    MESSAGE("no second pin (CONFIG_ESPP_HW_TEST_LED_GPIO_2 = -1): skipped");
    return;
  }
  const std::vector<espp::Led::ChannelConfig> channels{channel(kGpio, LEDC_CHANNEL_0),
                                                       channel(kGpio2, LEDC_CHANNEL_1)};
  {
    espp::Led led(led_config(channels));
    watch(kGpio);
    watch(kGpio2);
    REQUIRE(led.set_duty(LEDC_CHANNEL_0, 20.0f));
    REQUIRE(led.set_duty(LEDC_CHANNEL_1, 80.0f));
    settle();
    const auto a = measure(kGpio);
    const auto b = measure(kGpio2);
    MESSAGE("channel 0: " << a.duty_percent << " %, channel 1: " << b.duty_percent << " %");
    CHECK(std::abs(a.duty_percent - 20.0f) < 3.0f);
    CHECK(std::abs(b.duty_percent - 80.0f) < 3.0f);

    const int64_t t0 = now_us();
    REQUIRE(led.set_fade_with_time(LEDC_CHANNEL_0, 100.0f, 200));
    REQUIRE(led.set_fade_with_time(LEDC_CHANNEL_1, 0.0f, 50));
    REQUIRE(spin_until([&led] { return led.can_change(LEDC_CHANNEL_1); }, 1'000'000));
    const int64_t short_done = now_us() - t0;
    CHECK_FALSE(led.can_change(LEDC_CHANNEL_0)); // still fading
    REQUIRE(spin_until([&led] { return led.can_change(LEDC_CHANNEL_0); }, 1'000'000));
    const int64_t long_done = now_us() - t0;
    MESSAGE("the 50 ms fade ended after " << short_done << " us, the 200 ms one after " << long_done
                                          << " us");
    CHECK(short_done < 100'000);
    CHECK(long_done >= 150'000);
    settle();
    CHECK(std::abs(*led.get_duty(LEDC_CHANNEL_0) - 100.0f) < 0.1f);
    CHECK(*led.get_duty(LEDC_CHANNEL_1) == 0.0f);
    REQUIRE(led.set_duty(LEDC_CHANNEL_0, 0.0f));
  }
  release(channels);
}

TEST_CASE("two Leds on different timers run together; destroying one leaves the other working") {
  if (!kHasGpio2) {
    MESSAGE("no second pin (CONFIG_ESPP_HW_TEST_LED_GPIO_2 = -1): skipped");
    return;
  }
  const std::vector<espp::Led::ChannelConfig> channels_a{
      channel(kGpio, LEDC_CHANNEL_0, LEDC_TIMER_0, 25.0f)};
  const std::vector<espp::Led::ChannelConfig> channels_b{
      channel(kGpio2, LEDC_CHANNEL_1, LEDC_TIMER_1, 75.0f)};
  {
    auto a = std::make_unique<espp::Led>(led_config(channels_a, LEDC_TIMER_0, 5000));
    espp::Led b(led_config(channels_b, LEDC_TIMER_1, 1000));
    watch(kGpio);
    watch(kGpio2);
    settle();
    const auto pa = measure(kGpio, 50'000);
    const auto pb = measure(kGpio2, 50'000);
    MESSAGE("Led a: " << pa.frequency_hz << " Hz, " << pa.duty_percent
                      << " %; Led b: " << pb.frequency_hz << " Hz, " << pb.duty_percent << " %");
    CHECK(std::abs(pa.frequency_hz - 5000.0f) < 5000.0f * 0.03f);
    CHECK(std::abs(pa.duty_percent - 25.0f) < 3.0f);
    CHECK(std::abs(pb.frequency_hz - 1000.0f) < 1000.0f * 0.03f);
    CHECK(std::abs(pb.duty_percent - 75.0f) < 3.0f);

    // both fade; a is destroyed while it (and b) fade
    REQUIRE(a->set_fade_with_time(LEDC_CHANNEL_0, 100.0f, 150));
    REQUIRE(b.set_fade_with_time(LEDC_CHANNEL_1, 0.0f, 300));
    a.reset();
    CHECK_FALSE(b.can_change(LEDC_CHANNEL_1));
    // b's fade-end interrupt still reaches b
    REQUIRE(spin_until([&b] { return b.can_change(LEDC_CHANNEL_1); }, 1'000'000));
    REQUIRE(b.set_fade_with_time(LEDC_CHANNEL_1, 50.0f, 50));
    REQUIRE(spin_until([&b] { return b.can_change(LEDC_CHANNEL_1); }, 1'000'000));
    settle();
    CHECK(std::abs(*b.get_duty(LEDC_CHANNEL_1) - 50.0f) < 0.1f);
    CHECK(std::abs(measure(kGpio2, 50'000).duty_percent - 50.0f) < 3.0f);
  }
  release(channels_a);
  release(channels_b);
}

TEST_CASE("destroying a Led waits for its fade, then unregisters its fade callback (#992)") {
  const std::vector<espp::Led::ChannelConfig> channels{channel(kGpio, LEDC_CHANNEL_0)};
  // The fade service is installed here, as by code that uses the LEDC fades
  // directly: the Led uses it and leaves it installed (the last Led only
  // uninstalls a fade service a Led installed), so the channel's fade record,
  // with whatever the Led registered on it, outlives the Led. (The LEDC needs a
  // timer configured before the fade service can be installed.)
  ledc_timer_config_t timer = {};
  timer.speed_mode = LEDC_LOW_SPEED_MODE;
  timer.timer_num = LEDC_TIMER_0;
  timer.duty_resolution = LEDC_TIMER_13_BIT;
  timer.freq_hz = kFrequencyHz;
  timer.clk_cfg = kClock;
  REQUIRE(ledc_timer_config(&timer) == ESP_OK);
  espp::Led::uninstall_isr(); // in case an earlier Led left its fade service installed
  REQUIRE(ledc_fade_func_install(0) == ESP_OK);
  auto led = std::make_unique<espp::Led>(led_config(channels));
  REQUIRE(led->set_fade_with_time(LEDC_CHANNEL_0, 100.0f, 100));
  const int64_t t0 = now_us();
  led.reset();
  const int64_t took = now_us() - t0;
  MESSAGE("destroying a Led at the start of a 100 ms fade took " << took << " us");
  CHECK(took >= 70'000);

  // a fade on the channel now (the LEDC driver used directly; the destroyed
  // Led released the channel, so it is configured again) must not call back
  // into the destroyed Led (before #992 it gave its deleted semaphore)
  ledc_channel_config_t direct = {};
  direct.gpio_num = kGpio;
  direct.speed_mode = LEDC_LOW_SPEED_MODE;
  direct.channel = LEDC_CHANNEL_0;
  direct.timer_sel = LEDC_TIMER_0;
  direct.duty = 8191;
  REQUIRE(ledc_channel_config(&direct) == ESP_OK);
  CHECK(ledc_set_fade_with_time(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0, 30) == ESP_OK);
  CHECK(ledc_fade_start(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, LEDC_FADE_WAIT_DONE) == ESP_OK);
  std::this_thread::sleep_for(10ms);
  CHECK(heap_caps_check_integrity_all(true));

  // and a new Led on the channel gets its own fade-end interrupts
  {
    espp::Led again(led_config(channels));
    REQUIRE(again.set_fade_with_time(LEDC_CHANNEL_0, 100.0f, 50));
    CHECK(spin_until([&again] { return again.can_change(LEDC_CHANNEL_0); }, 1'000'000));
    REQUIRE(again.set_duty(LEDC_CHANNEL_0, 0.0f));
  }
  // the fade service installed above is still installed
  CHECK(ledc_fade_func_install(0) == ESP_ERR_INVALID_STATE);
  ledc_fade_func_uninstall();
  release(channels);
}

TEST_CASE("Leds can be created, faded and destroyed mid-fade repeatedly without leaking (#992)") {
  std::vector<espp::Led::ChannelConfig> channels{channel(kGpio, LEDC_CHANNEL_0)};
  if (kHasGpio2)
    channels.push_back(channel(kGpio2, LEDC_CHANNEL_1));
  auto run_once = [&channels](int i) {
    {
      espp::Led led(led_config(channels));
      for (const auto &c : channels) {
        // every other round, one channel is left still
        if (i % 2 == 0 || c.channel == LEDC_CHANNEL_0)
          REQUIRE(led.set_fade_with_time(c.channel, 100.0f, 20));
      }
      // destroyed mid-fade: waits for the fade
    }
    release(channels);
  };
  run_once(0);
  const size_t before = free_heap();
  const int64_t t0 = now_us();
  for (int i = 0; i < 20; i++) {
    run_once(i);
  }
  const int64_t took = now_us() - t0;
  const size_t after = free_heap();
  MESSAGE("20 Leds (" << channels.size() << " channel(s)) destroyed mid-fade in " << took
                      << " us; free heap before " << before << " B, after: " << after << " B");
  CHECK(took >= 20 * 15'000); // each destructor waited for its 20 ms fade
  CHECK(after + 256 >= before);
  CHECK(heap_caps_check_integrity_all(true));
}

TEST_CASE("get_duty returns the duty just set, not the one the hardware still has until the "
          "next PWM period") {
  // 100 Hz: a 10 ms PWM period, so a new duty takes up to 10 ms to reach the
  // duty register ledc_get_duty reads
  const std::vector<espp::Led::ChannelConfig> channels{channel(kGpio, LEDC_CHANNEL_0)};
  {
    espp::Led led(led_config(channels, LEDC_TIMER_0, 100));
    CHECK(*led.get_duty(LEDC_CHANNEL_0) == 0.0f);
    for (float duty : {25.0f, 75.0f, 10.0f, 100.0f, 0.0f, 50.0f}) {
      REQUIRE(led.set_duty(LEDC_CHANNEL_0, duty));
      const auto read = led.get_duty(LEDC_CHANNEL_0);
      REQUIRE(read.has_value());
      MESSAGE("set_duty(" << duty << " %), then at once get_duty: " << *read << " %");
      CHECK(std::abs(*read - duty) < 0.1f);
    }
    REQUIRE(led.set_pwm(LEDC_CHANNEL_0, 200, 30.0f));
    CHECK(std::abs(*led.get_duty(LEDC_CHANNEL_0) - 30.0f) < 0.1f);

    // during a fade, get_duty follows the fade; once it ends, its target
    REQUIRE(led.set_fade_with_time(LEDC_CHANNEL_0, 90.0f, 200));
    std::this_thread::sleep_for(100ms);
    const float halfway = *led.get_duty(LEDC_CHANNEL_0);
    MESSAGE("half way through a fade from 30 % to 90 %, get_duty: " << halfway << " %");
    CHECK(halfway > 35.0f);
    CHECK(halfway < 85.0f);
    REQUIRE(spin_until([&led] { return led.can_change(LEDC_CHANNEL_0); }, 1'000'000));
    CHECK(std::abs(*led.get_duty(LEDC_CHANNEL_0) - 90.0f) < 0.1f);
    REQUIRE(led.set_duty(LEDC_CHANNEL_0, 0.0f));
  }
  release(channels);
}

TEST_CASE("destroying a Led stops its PWM and releases its pin for reuse") {
  const auto pin = static_cast<gpio_num_t>(kGpio);
  for (bool invert : {false, true}) {
    auto c = channel(kGpio, LEDC_CHANNEL_0, LEDC_TIMER_0, 50.0f);
    c.output_invert = invert;
    {
      espp::Led led(led_config({c}));
      watch(kGpio);
      settle();
      const auto pwm = measure(kGpio);
      MESSAGE("output_invert " << invert << ": a 50 % Led on the pin: " << pwm.duty_percent
                               << " %");
      CHECK(std::abs(pwm.duty_percent - 50.0f) < 3.0f);
      CHECK(esp_gpio_is_reserved(BIT64(kGpio)));
    }
    // the LEDC no longer reserves the pin
    CHECK_FALSE(esp_gpio_is_reserved(BIT64(kGpio)));
    // nor drives it: the pin follows a pull-down, then a pull-up (before the
    // fix the LEDC kept driving its last duty, 50 %, on the pin)
    gpio_input_enable(pin);
    gpio_pullup_dis(pin);
    gpio_pulldown_en(pin);
    esp_rom_delay_us(100);
    const float pulled_down = measure(kGpio).duty_percent;
    gpio_pulldown_dis(pin);
    gpio_pullup_en(pin);
    esp_rom_delay_us(100);
    const float pulled_up = measure(kGpio).duty_percent;
    gpio_pullup_dis(pin);
    MESSAGE("output_invert " << invert << ": after the Led was destroyed, the pin with a "
                             << "pull-down is high " << pulled_down << " % of the time, with a "
                             << "pull-up " << pulled_up << " %");
    CHECK(pulled_down == 0.0f);
    CHECK(pulled_up == 100.0f);
  }

  // the pin works as a plain GPIO
  gpio_config_t io = {};
  io.pin_bit_mask = BIT64(kGpio);
  io.mode = GPIO_MODE_INPUT_OUTPUT;
  REQUIRE(gpio_config(&io) == ESP_OK);
  for (int level : {1, 0, 1, 0}) {
    gpio_set_level(pin, level);
    esp_rom_delay_us(10);
    CHECK(gpio_get_level(pin) == level);
  }

  // and for a new Led
  const std::vector<espp::Led::ChannelConfig> channels{
      channel(kGpio, LEDC_CHANNEL_0, LEDC_TIMER_0, 30.0f)};
  {
    espp::Led led(led_config(channels));
    watch(kGpio);
    settle();
    const auto pwm = measure(kGpio);
    MESSAGE("a new Led at 30 % on the released pin: " << pwm.duty_percent << " %");
    CHECK(std::abs(pwm.duty_percent - 30.0f) < 3.0f);
  }
  release(channels);
}

TEST_CASE("the last Led uninstalls the fade service a Led installed, and only that one") {
  if (!kHasGpio2) {
    MESSAGE("no second pin (CONFIG_ESPP_HW_TEST_LED_GPIO_2 = -1): skipped");
    return;
  }
  const std::vector<espp::Led::ChannelConfig> channels_a{channel(kGpio, LEDC_CHANNEL_0)};
  const std::vector<espp::Led::ChannelConfig> channels_b{channel(kGpio2, LEDC_CHANNEL_1)};
  {
    auto a = std::make_unique<espp::Led>(led_config(channels_a));
    espp::Led b(led_config(channels_b));
    // installed (by a)
    CHECK(ledc_fade_func_install(0) == ESP_ERR_INVALID_STATE);
    a.reset();
    // still installed for b, whose fades still end
    REQUIRE(b.set_fade_with_time(LEDC_CHANNEL_1, 100.0f, 50));
    CHECK(spin_until([&b] { return b.can_change(LEDC_CHANNEL_1); }, 1'000'000));
  }
  // b was the last Led: the fade service is no longer installed (before the fix
  // it stayed installed: ESP_ERR_INVALID_STATE), so it can be installed here
  const esp_err_t install = ledc_fade_func_install(0);
  MESSAGE(
      "installing the fade service after the last Led was destroyed: " << esp_err_to_name(install));
  REQUIRE(install == ESP_OK);
  {
    // a Led uses the fade service installed by other code...
    espp::Led c(led_config(channels_a));
    REQUIRE(c.set_fade_with_time(LEDC_CHANNEL_0, 100.0f, 50));
    CHECK(spin_until([&c] { return c.can_change(LEDC_CHANNEL_0); }, 1'000'000));
  }
  // ...and leaves it installed
  CHECK(ledc_fade_func_install(0) == ESP_ERR_INVALID_STATE);
  ledc_fade_func_uninstall();
  release(channels_a);
  release(channels_b);
}

TEST_CASE("a Led whose timer cannot be configured says so, refuses changes, and is destroyed "
          "promptly") {
  const std::vector<espp::Led::ChannelConfig> channels{channel(kGpio, LEDC_CHANNEL_0)};
  {
    // 13-bit duty at 40 MHz needs a 330 GHz clock: the timer cannot be configured
    espp::Led led(led_config(channels, LEDC_TIMER_0, 40'000'000));
    CHECK_FALSE(led.is_valid());
    CHECK_FALSE(led.set_duty(LEDC_CHANNEL_0, 50.0f));
    CHECK_FALSE(led.set_pwm(LEDC_CHANNEL_0, 1000, 50.0f));
    // before the fix the fade started, never ended (nothing clocks it), and the
    // destructor (and any later call) blocked forever
    CHECK_FALSE(led.set_fade_with_time(LEDC_CHANNEL_0, 100.0f, 100));
  }
  {
    // and a valid Led on the same timer afterwards works
    espp::Led led(led_config(channels));
    CHECK(led.is_valid());
    REQUIRE(led.set_fade_with_time(LEDC_CHANNEL_0, 100.0f, 50));
    CHECK(spin_until([&led] { return led.can_change(LEDC_CHANNEL_0); }, 1'000'000));
  }
  release(channels);
}

TEST_CASE("destroying a Led whose fade cannot end stops the fade after its expected end plus a "
          "second") {
  const std::vector<espp::Led::ChannelConfig> channels{channel(kGpio, LEDC_CHANNEL_0)};
  auto led = std::make_unique<espp::Led>(led_config(channels));
  REQUIRE(led->is_valid());
  REQUIRE(led->set_fade_with_time(LEDC_CHANNEL_0, 100.0f, 200));
  const int64_t t0 = now_us();
  // with its timer paused the fade makes no progress, so it never ends
  REQUIRE(ledc_timer_pause(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0) == ESP_OK);
  led.reset();
  const int64_t took = now_us() - t0;
  MESSAGE("destroying a Led with a stalled 200 ms fade took " << took << " us");
  // 200 ms fade + 1 s grace (before the fix: forever)
  CHECK(took > 1'100'000);
  CHECK(took < 1'500'000);
  ledc_timer_resume(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0);
  // the channel is usable again by a new Led
  {
    espp::Led again(led_config(channels));
    REQUIRE(again.set_fade_with_time(LEDC_CHANNEL_0, 50.0f, 50));
    CHECK(spin_until([&again] { return again.can_change(LEDC_CHANNEL_0); }, 1'000'000));
  }
  release(channels);
}
