// Hardware tests of espp::Camera with a MIPI-CSI camera sensor connected, on the
// SCCB pins set in components/camera/hardware_test/Kconfig and the sensor
// enabled in the board file (e.g. the SC2336 module of the ESP32-P4 Function EV
// Board). See test/hardware/README.md.
#include <doctest/doctest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <thread>
#include <type_traits>

#include <esp_heap_caps.h>

#include "camera.hpp"
#include "i2c.hpp"

using namespace std::chrono_literals;
using PixelFormat = espp::Camera::PixelFormat;

// The pipeline and the task point back at the Camera
static_assert(!std::is_copy_constructible_v<espp::Camera>);
static_assert(!std::is_move_constructible_v<espp::Camera>);

namespace {

// The sensor's SCCB bus, shared by every test (as a BSP's internal bus would be)
espp::I2c &sccb_bus() {
  static espp::I2c bus({
      .port = I2C_NUM_0,
      .sda_io_num = static_cast<gpio_num_t>(CONFIG_ESPP_HW_TEST_CAMERA_SDA_GPIO),
      .scl_io_num = static_cast<gpio_num_t>(CONFIG_ESPP_HW_TEST_CAMERA_SCL_GPIO),
      .sda_pullup_en = GPIO_PULLUP_ENABLE,
      .scl_pullup_en = GPIO_PULLUP_ENABLE,
  });
  return bus;
}

// What the frame callback saw
struct Seen {
  std::atomic<int> frames{0};
  std::atomic<size_t> size{0};
  std::atomic<int> width{0};
  std::atomic<int> height{0};
  std::atomic<int> format{-1};
  std::atomic<uint32_t> last_sequence{0};
  std::atomic<bool> sequence_increases{true};
};

espp::Camera::Config config(Seen &seen, PixelFormat format = PixelFormat::RGB565) {
  return {
      .sccb = {.bus = sccb_bus().native_bus_handle()},
      .interface =
          espp::Camera::CsiConfig{
              .reset_pin = static_cast<gpio_num_t>(CONFIG_ESPP_HW_TEST_CAMERA_RESET_GPIO),
              .pwdn_pin = static_cast<gpio_num_t>(CONFIG_ESPP_HW_TEST_CAMERA_PWDN_GPIO),
          },
      .format = format,
      .on_frame =
          [&seen](const espp::Camera::Frame &frame) {
            if (seen.frames > 0 && frame.sequence <= seen.last_sequence) {
              seen.sequence_increases = false;
            }
            seen.last_sequence = frame.sequence;
            seen.size = frame.size;
            seen.width = frame.width;
            seen.height = frame.height;
            seen.format = static_cast<int>(frame.format);
            ++seen.frames;
          },
  };
}

template <typename F> bool wait_until(F done, std::chrono::milliseconds timeout) {
  auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!done()) {
    if (std::chrono::steady_clock::now() > deadline)
      return false;
    std::this_thread::sleep_for(5ms);
  }
  return true;
}

size_t free_heap() { return heap_caps_get_free_size(MALLOC_CAP_DEFAULT); }

} // namespace

TEST_CASE("a camera streams RGB565 frames until it is stopped") {
  Seen seen;
  espp::Camera camera(config(seen));
  CHECK_FALSE(camera.is_running());
  CHECK(camera.width() == 0);
  REQUIRE(camera.start());
  CHECK(camera.is_running());
  CHECK(camera.start()); // already running: still true
  CHECK(camera.width() > 0);
  CHECK(camera.height() > 0);
  CHECK_FALSE(camera.device_name().empty());
  MESSAGE("device ", camera.device_name(), ", sensor mode ", camera.sensor_mode(), ", ",
          camera.width(), "x", camera.height());

  std::this_thread::sleep_for(1s);
  const int frames = seen.frames;
  MESSAGE(frames, " frames in 1 s");
  CHECK(frames >= 10);
  CHECK(seen.width == camera.width());
  CHECK(seen.height == camera.height());
  CHECK(seen.format == static_cast<int>(PixelFormat::RGB565));
  CHECK(seen.size == static_cast<size_t>(camera.width()) * camera.height() * 2);
  CHECK(seen.sequence_increases);

  camera.stop();
  CHECK_FALSE(camera.is_running());
  CHECK(camera.width() == 0);
  CHECK(camera.device_name().empty());
  // the task has been joined: every counted frame reached the callback
  CHECK(camera.frame_count() == static_cast<uint32_t>(seen.frames));
  const int after_stop = seen.frames;
  std::this_thread::sleep_for(300ms);
  CHECK(seen.frames == after_stop);
  camera.stop(); // stopping again is harmless
}

TEST_CASE("every pixel format the pipeline offers streams frames of that format") {
  Seen seen;
  espp::Camera camera(config(seen));
  REQUIRE(camera.start());
  const auto formats = camera.supported_formats();
  REQUIRE_FALSE(formats.empty());
  CHECK(std::find(formats.begin(), formats.end(), PixelFormat::RGB565) != formats.end());
  camera.stop();

  for (auto format : formats) {
    CAPTURE(espp::Camera::to_string(format));
    Seen in_format;
    REQUIRE(camera.start(config(in_format, format)));
    CHECK(camera.format() == format);
    CHECK(wait_until([&] { return in_format.frames >= 5; }, 2s));
    CHECK(in_format.format == static_cast<int>(format));
    const size_t pixels = static_cast<size_t>(camera.width()) * camera.height();
    if (format != PixelFormat::JPEG) {
      CHECK(in_format.size >= pixels * espp::Camera::bits_per_pixel(format) / 8);
    }
    MESSAGE(espp::Camera::to_string(format), ": ", camera.width(), "x", camera.height(), ", ",
            in_format.size.load(), " bytes per frame");
    camera.stop();
  }
}

TEST_CASE("a format the pipeline does not offer fails to start, and the camera recovers") {
  Seen seen;
  espp::Camera camera(config(seen));
  REQUIRE(camera.start());
  auto formats = camera.supported_formats();
  camera.stop();
  PixelFormat missing = PixelFormat::JPEG;
  REQUIRE(std::find(formats.begin(), formats.end(), missing) == formats.end());

  CHECK_FALSE(camera.start(config(seen, missing)));
  CHECK_FALSE(camera.is_running());
  CHECK(camera.width() == 0);
  REQUIRE(camera.start(config(seen)));
  CHECK(wait_until([&] { return seen.frames >= 5; }, 2s));
}

TEST_CASE("a running camera cannot be reconfigured; stop() first") {
  Seen seen;
  espp::Camera camera(config(seen));
  REQUIRE(camera.start());
  CHECK_FALSE(camera.start(config(seen, PixelFormat::YUV422_UYVY)));
  CHECK(camera.format() == PixelFormat::RGB565);
  CHECK(camera.is_running());
}

TEST_CASE("an invalid configuration fails to start") {
  Seen seen;
  auto no_callback = config(seen);
  no_callback.on_frame = nullptr;
  espp::Camera camera(no_callback);
  CHECK_FALSE(camera.start());

  auto no_bus = config(seen);
  no_bus.sccb.bus = nullptr;
  CHECK_FALSE(camera.start(no_bus));

  auto too_many_buffers = config(seen);
  too_many_buffers.buffer_count = 100;
  CHECK_FALSE(camera.start(too_many_buffers));
  CHECK_FALSE(camera.is_running());

  // and none of that left the pipeline claimed
  CHECK(camera.start(config(seen)));
}

TEST_CASE("only one camera can run the pipeline at a time") {
  Seen seen1, seen2;
  espp::Camera first(config(seen1));
  espp::Camera second(config(seen2));
  REQUIRE(first.start());
  CHECK_FALSE(second.start());
  CHECK(wait_until([&] { return seen1.frames >= 3; }, 2s));
  first.stop();
  REQUIRE(second.start());
  CHECK(wait_until([&] { return seen2.frames >= 3; }, 2s));
}

TEST_CASE("destroying a running camera stops it and frees the pipeline") {
  Seen seen;
  {
    espp::Camera camera(config(seen));
    REQUIRE(camera.start());
    CHECK(wait_until([&] { return seen.frames >= 3; }, 2s));
  }
  const int frames = seen.frames;
  std::this_thread::sleep_for(200ms);
  CHECK(seen.frames == frames);
  Seen again;
  espp::Camera camera(config(again));
  CHECK(camera.start());
}

TEST_CASE("stop() from the frame callback stops after that frame, repeatedly, without leaking") {
  // the camera outlives the callbacks that reference it
  std::unique_ptr<espp::Camera> camera;
  std::atomic<int> frames{0};
  std::atomic<bool> stopped{false};
  std::atomic<int> frames_after_stop{0};
  std::atomic<bool> frame_readable{false};
  std::atomic<bool> running_after_stop{true};
  Seen unused;
  auto cfg = config(unused);
  cfg.on_frame = [&](const espp::Camera::Frame &frame) {
    if (stopped) {
      ++frames_after_stop;
      return;
    }
    if (++frames == 3) {
      camera->stop();
      running_after_stop = camera->is_running(); // (no doctest checks off the test task)
      // the frame stays valid until the callback returns
      volatile uint8_t sink = frame.data[0] ^ frame.data[frame.size - 1];
      (void)sink;
      frame_readable = true;
      stopped = true;
    }
  };
  camera = std::make_unique<espp::Camera>(cfg);

  size_t heap_after_first = 0;
  for (int cycle = 0; cycle < 15; ++cycle) {
    CAPTURE(cycle);
    frames = 0;
    stopped = false;
    frames_after_stop = 0;
    frame_readable = false;
    running_after_stop = true;
    REQUIRE(camera->start());
    REQUIRE(wait_until([&] { return stopped.load(); }, 3s));
    // the task tears the pipeline down right after the callback returns
    CHECK(wait_until([&] { return camera->width() == 0; }, 1s));
    std::this_thread::sleep_for(100ms);
    CHECK(frames_after_stop == 0);
    CHECK(frame_readable);
    CHECK_FALSE(running_after_stop);
    if (cycle == 1) {
      heap_after_first = free_heap();
    }
  }
  const size_t heap_after_last = free_heap();
  MESSAGE("free heap after cycle 1: ", heap_after_first, ", after cycle 14: ", heap_after_last);
  CHECK(heap_after_last + 4096 >= heap_after_first);
}

TEST_CASE("start() right after a stop() from the callback waits for its teardown") {
  std::unique_ptr<espp::Camera> camera;
  std::atomic<int> frames{0};
  std::atomic<bool> stop_in_callback{true};
  std::atomic<bool> stopped{false};
  Seen unused;
  auto cfg = config(unused);
  cfg.on_frame = [&](const espp::Camera::Frame &) {
    if (++frames == 3 && stop_in_callback) {
      camera->stop();
      stopped = true;
    }
  };
  camera = std::make_unique<espp::Camera>(cfg);
  REQUIRE(camera->start());
  REQUIRE(wait_until([&] { return stopped.load(); }, 3s));
  // immediately, while the camera task may still be tearing down
  stop_in_callback = false;
  frames = 0;
  REQUIRE(camera->start());
  CHECK(wait_until([&] { return frames >= 5; }, 2s));
  CHECK(camera->is_running());
  // the callback uses the locals above: stop the camera before they go
  camera.reset();
}

TEST_CASE("start() from the frame callback after stop() fails, and start() elsewhere works") {
  std::unique_ptr<espp::Camera> camera;
  std::atomic<int> frames{0};
  std::atomic<int> restart_result{-1};
  std::atomic<bool> restart_in_callback{true};
  Seen unused;
  auto cfg = config(unused);
  cfg.on_frame = [&](const espp::Camera::Frame &) {
    if (++frames == 3 && restart_in_callback) {
      camera->stop();
      restart_result = camera->start() ? 1 : 0;
    }
  };
  camera = std::make_unique<espp::Camera>(cfg);
  REQUIRE(camera->start());
  REQUIRE(wait_until([&] { return restart_result >= 0; }, 3s));
  CHECK(restart_result == 0);
  CHECK(wait_until([&] { return camera->width() == 0; }, 1s));
  CHECK_FALSE(camera->is_running());

  restart_in_callback = false;
  frames = 0;
  REQUIRE(camera->start());
  CHECK(wait_until([&] { return frames >= 5; }, 2s));
  // the callback uses the locals above: stop the camera before they go
  camera.reset();
}

TEST_CASE("a start(config) that fails keeps the previous configuration") {
  Seen seen;
  espp::Camera camera(config(seen));
  REQUIRE(camera.start());
  const auto formats = camera.supported_formats();
  camera.stop();
  if (std::find(formats.begin(), formats.end(), PixelFormat::JPEG) != formats.end()) {
    MESSAGE("this pipeline offers JPEG; nothing to test");
    return;
  }
  Seen unused;
  auto jpeg = config(unused);
  jpeg.format = PixelFormat::JPEG;
  CHECK_FALSE(camera.start(jpeg));
  CHECK_FALSE(camera.is_running());
  CHECK(camera.format() == PixelFormat::RGB565);
  // a plain start() uses the configuration that was last accepted
  REQUIRE(camera.start());
  CHECK(wait_until([&] { return seen.frames >= 3; }, 2s));
  CHECK(seen.format == static_cast<int>(PixelFormat::RGB565));
  camera.stop();
}

TEST_CASE("image controls report their range and accept values while running") {
  using Control = espp::Camera::Control;
  Seen seen;
  espp::Camera camera(config(seen));
  // not running: nothing to talk to
  CHECK_FALSE(camera.set_control(Control::CONTRAST, 128));
  CHECK_FALSE(camera.control_range(Control::CONTRAST).has_value());
  REQUIRE(camera.start());

  auto contrast = camera.control_range(Control::CONTRAST);
  REQUIRE(contrast.has_value());
  CHECK(contrast->minimum < contrast->maximum);
  const int32_t value = (contrast->minimum + contrast->maximum) / 2 + 10;
  CHECK(camera.set_control(Control::CONTRAST, value));
  auto read_back = camera.get_control(Control::CONTRAST);
  REQUIRE(read_back.has_value());
  CHECK(*read_back == value);
  CHECK(camera.set_control(Control::CONTRAST, contrast->default_value));

  if (auto hflip = camera.control_range(Control::HFLIP)) {
    CHECK(camera.set_control(Control::HFLIP, 1));
    CHECK(camera.set_control(Control::HFLIP, 0));
  }
  // controls do not disturb streaming
  const int frames = seen.frames;
  CHECK(wait_until([&] { return seen.frames >= frames + 5; }, 2s));
}
