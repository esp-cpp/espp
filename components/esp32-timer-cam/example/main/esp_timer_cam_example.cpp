#include "sdkconfig.h"

#include <chrono>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <esp_heap_caps.h>
#include <mdns.h>

#include "cli.hpp"
#include "esp32-timer-cam.hpp"
#include "heap_monitor.hpp"
#include "nvs.hpp"
#include "task.hpp"
#include "task_monitor.hpp"
#include "tcp_socket.hpp"
#include "udp_socket.hpp"
#include "wifi_sta.hpp"
#include "wifi_sta_menu.hpp"

#include "rtsp_server.hpp"

using namespace std::chrono_literals;

static espp::Logger logger({.tag = "Camera Streamer", .level = espp::Logger::Verbosity::INFO});

namespace {
constexpr auto dma_pressure_backoff = 250ms;
constexpr auto target_stream_period = 100ms;
constexpr size_t min_dma_free_bytes_for_streaming = 12 * 1024;
constexpr size_t min_dma_largest_block_for_streaming = 4 * 1024;
} // namespace

std::recursive_mutex server_mutex;
std::unique_ptr<espp::Task> memory_monitor_task;
std::unique_ptr<espp::TaskMonitor> task_monitor;
std::shared_ptr<espp::RtspServer> rtsp_server;
std::atomic<size_t> frames_streamed{0};

bool initialize_camera();
bool start_rtsp_server(std::string_view server_address, int server_port);
void on_camera_frame(const espp::Camera::Frame &frame);
bool memory_monitor_task_fn(std::mutex &m, std::condition_variable &cv, bool &task_notified);

extern "C" void app_main(void) {
  logger.info("Bootup");

  //! [esp timer cam example]
  auto &timer_cam = espp::EspTimerCam::get();

  // initialize RTC
  if (!timer_cam.initialize_rtc()) {
    logger.error("Could not initialize RTC");
    return;
  }

  // initialize LED
  static constexpr float disconnected_led_breathing_period = 1.0f;
  static constexpr float connected_led_breathing_period = 3.5f;
  if (!timer_cam.initialize_led(disconnected_led_breathing_period)) {
    logger.error("Could not initialize LED");
    return;
  }
  timer_cam.start_led_breathing();
  //! [esp timer cam example]

  // initialize camera
  logger.info("Initializing camera");
  if (!initialize_camera()) {
    logger.error("Could not initialize camera");
    return;
  }

  logger.info("Starting memory monitors");
  task_monitor = std::make_unique<espp::TaskMonitor>(espp::TaskMonitor::Config{.period = 30s});
  memory_monitor_task = espp::Task::make_unique(espp::Task::Config{
      .callback = memory_monitor_task_fn,
      .task_config =
          {
              .name = "Memory Monitor",
              .stack_size_bytes = 6 * 1024,
          },
      .log_level = espp::Logger::Verbosity::WARN,
  });

  // initialize WiFi
  logger.info("Initializing WiFi");
  espp::WifiSta wifi_sta(
      {.ssid = CONFIG_ESP_WIFI_SSID,
       .password = CONFIG_ESP_WIFI_PASSWORD,
       .num_connect_retries = CONFIG_ESP_MAXIMUM_RETRY,
       .on_connected =
           []() {
             static auto &timer_cam = espp::EspTimerCam::get();
             timer_cam.set_led_breathing_period(connected_led_breathing_period);
             memory_monitor_task->start();
           },
       .on_disconnected =
           []() {
             logger.info("WiFi disconnected, stopping RTSP streaming");
             memory_monitor_task->stop();
             static auto &timer_cam = espp::EspTimerCam::get();
             timer_cam.set_led_breathing_period(disconnected_led_breathing_period);
             std::lock_guard<std::recursive_mutex> lock(server_mutex);
             logger.info("Stopping RTSP server");
             rtsp_server.reset();
             logger.info("Deiniting MDNS");
             mdns_free();
           },
       .on_got_ip =
           [](ip_event_got_ip_t *eventdata) {
             auto server_address = fmt::format("{}.{}.{}.{}", IP2STR(&eventdata->ip_info.ip));
             logger.info("got IP: {}", server_address);
             // create the camera and rtsp server, and the cv/m
             // they'll use to communicate
             std::lock_guard<std::recursive_mutex> lock(server_mutex);
             // the camera streams from boot: its frames go to the server
             // (while it has sessions) once it is up
             if (!start_rtsp_server(server_address, CONFIG_RTSP_SERVER_PORT)) {
               logger.error("RTSP server failed to start");
             }
           }});

  if (esp_wifi_set_ps(WIFI_PS_NONE) != ESP_OK) {
    logger.warn("Could not disable WiFi power save; RTSP streaming may hit TX backpressure");
  } else {
    logger.info("Disabled WiFi power save for RTSP streaming");
  }

  espp::WifiStaMenu sta_menu(wifi_sta);
  auto root_menu = sta_menu.get();
  root_menu->Insert(
      "memory",
      [](std::ostream &out) {
        out << "Frames streamed: " << frames_streamed.load() << std::endl;
        out << espp::HeapMonitor::get_table(
                   {MALLOC_CAP_DEFAULT, MALLOC_CAP_INTERNAL, MALLOC_CAP_SPIRAM, MALLOC_CAP_DMA})
            << std::endl;
      },
      "Display current heap monitor information.");
  root_menu->Insert(
      "battery",
      [](std::ostream &out) {
        static auto &timer_cam = espp::EspTimerCam::get();
        out << fmt::format("Battery voltage: {:.2f}\n", timer_cam.get_battery_voltage());
      },
      "Display the current battery voltage.");

  cli::Cli cli(std::move(root_menu));
  cli::SetColor();
  cli.ExitAction([](auto &out) { out << "Goodbye and thanks for all the fish.\n"; });

  espp::Cli input(cli);
  input.SetInputHistorySize(10);
  input.Start();
}

bool initialize_camera() {
  //! [esp timer cam camera example]
  // The BSP describes the camera (OV3660 on the DVP interface, JPEG): stream
  // QVGA (320x240) JPEG frames, which RTSP / MJPEG carries well over WiFi.
  auto &timer_cam = espp::EspTimerCam::get();
  auto config = timer_cam.camera_config(on_camera_frame);
  config.max_width = 320;
  std::get<espp::Camera::DvpConfig>(config.interface).jpeg_quality = 15;
  if (!timer_cam.initialize_camera(config)) {
    return false;
  }
  auto *camera = timer_cam.camera();
  logger.info("Camera: {} ({} {}x{})", camera->sensor_mode(),
              espp::Camera::to_string(camera->format()), camera->width(), camera->height());
  //! [esp timer cam camera example]
  return true;
}

bool start_rtsp_server(std::string_view server_address, int server_port) {
  logger.info("Creating RTSP server at {}:{}", server_address, server_port);
  std::lock_guard<std::recursive_mutex> lock(server_mutex);
  rtsp_server = std::make_shared<espp::RtspServer>(
      espp::RtspServer::Config{.server_address = std::string(server_address),
                               .port = server_port,
                               .path = "mjpeg/1",
                               .log_level = espp::Logger::Verbosity::WARN});
  rtsp_server->set_session_log_level(espp::Logger::Verbosity::WARN);
  if (!rtsp_server->start()) {
    logger.error("Failed to start RTSP server on {}:{}", server_address, server_port);
    rtsp_server.reset();
    return false;
  }

  // initialize mDNS
  logger.info("Initializing mDNS");
  esp_err_t err = mdns_init();
  if (err != ESP_OK) {
    logger.error("Could not initialize mDNS: {}", err);
    rtsp_server.reset();
    return false;
  }

  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  std::string hostname = fmt::format("camera-streamer-{:x}{:x}{:x}", mac[3], mac[4], mac[5]);
  err = mdns_hostname_set(hostname.c_str());
  if (err != ESP_OK) {
    logger.error("Could not set mDNS hostname: {}", err);
    mdns_free();
    rtsp_server.reset();
    return false;
  }
  logger.info("mDNS hostname set to '{}'", hostname);
  err = mdns_instance_name_set("Camera Streamer");
  if (err != ESP_OK) {
    logger.error("Could not set mDNS instance name: {}", err);
    mdns_free();
    rtsp_server.reset();
    return false;
  }
  err = mdns_service_add("RTSP Server", "_rtsp", "_tcp", server_port, NULL, 0);
  if (err != ESP_OK) {
    logger.error("Could not add mDNS service: {}", err);
    mdns_free();
    rtsp_server.reset();
    return false;
  }
  logger.info("mDNS initialized");
  return true;
}

// Runs on the camera task for every frame: send it to the RTSP server when
// it has sessions, at most every target_stream_period (or what the server
// recommends), and skip it while the DMA-capable heap is under pressure. The
// server mutex is held while sending, so a WiFi disconnect (which destroys the
// server) waits for the send instead of the server being destroyed here.
void on_camera_frame(const espp::Camera::Frame &frame) {
  static auto next_send = std::chrono::steady_clock::time_point{};
  static auto last_pressure_log = std::chrono::steady_clock::time_point{};
  const auto now = std::chrono::steady_clock::now();
  if (now < next_send) {
    return;
  }

  std::lock_guard<std::recursive_mutex> lock(server_mutex);
  if (!rtsp_server || !rtsp_server->has_active_sessions()) {
    return;
  }
  auto capture_period =
      std::max(std::chrono::duration_cast<std::chrono::milliseconds>(target_stream_period),
               rtsp_server->get_recommended_capture_period());
  if (auto cooldown = rtsp_server->get_capture_cooldown(); cooldown > 0ms) {
    next_send = now + std::max(capture_period, cooldown);
    return;
  }

  auto dma_free = heap_caps_get_free_size(MALLOC_CAP_DMA);
  auto dma_largest = heap_caps_get_largest_free_block(MALLOC_CAP_DMA);
  if (dma_free < min_dma_free_bytes_for_streaming ||
      dma_largest < min_dma_largest_block_for_streaming) {
    if (now - last_pressure_log >= 2s) {
      logger.warn("Pausing streaming to recover DMA pressure: free={} B, largest_block={} B",
                  dma_free, dma_largest);
      last_pressure_log = now;
    }
    next_send = now + dma_pressure_backoff;
    return;
  }

  // only whole JPEG images (ending with the EOI marker)
  if (frame.size < 2 || frame.data[frame.size - 2] != 0xFF || frame.data[frame.size - 1] != 0xD9) {
    return;
  }
  rtsp_server->send_frame(std::span<const uint8_t>(frame.data, frame.size));
  frames_streamed++;
  next_send = now + capture_period;
}

bool memory_monitor_task_fn(std::mutex &m, std::condition_variable &cv, bool &task_notified) {
  auto start = std::chrono::high_resolution_clock::now();
  static size_t last_frames_streamed = 0;
  auto total_frames = frames_streamed.load();
  auto delta_frames = total_frames - last_frames_streamed;
  last_frames_streamed = total_frames;
  logger.info("Frames streamed: {} (+{} in last interval)\n{}", total_frames, delta_frames,
              espp::HeapMonitor::get_table(
                  {MALLOC_CAP_DEFAULT, MALLOC_CAP_INTERNAL, MALLOC_CAP_SPIRAM, MALLOC_CAP_DMA}));
  {
    std::unique_lock<std::mutex> lk(m);
    auto stop_requested =
        cv.wait_until(lk, start + 10s, [&task_notified] { return task_notified; });
    task_notified = false;
    if (stop_requested) {
      return true;
    }
  }
  return false;
}
