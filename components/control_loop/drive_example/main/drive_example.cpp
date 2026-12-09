// Drive Lab example: a differential-drive base you drive from the browser.
//
// Runs an espp::DifferentialDrive at 1 kHz -- an espp::TrajectoryPlanner
// shaping a joystick target into velocity / acceleration / jerk-limited
// motion, then a PI speed loop per wheel around a simulated DC motor, then the
// wheel speeds back to the base's velocity and pose -- and serves it to the
// hosted Drive Lab web app (drive_lab.html) over USB (WebUSB or Web Serial)
// through espp::DriveService (protocol: drive_protocol.hpp, dispatcher module
// 13) and its espp::Telemetry (module 3: targets, planned and measured
// velocities, wheel loops, pose). From the web app you drive it with an
// on-screen joystick, the keyboard or a gamepad, watch it move top-down, and
// tune the planner, the wheel loops, the wheel motors and the geometry.
//
// The wheels are simulated, so the example needs no hardware. For a real base,
// give the DifferentialDrive per-wheel measure / actuate callbacks (read the
// wheel encoders' speed, drive the motor drivers).
//
// The system console / logs go to UART0.

#include <chrono>
#include <cstdint>
#include <mutex>
#include <span>
#include <string>
#include <thread>

#include "coredump.hpp"
#include "coredump_service.hpp"
#include "differential_drive.hpp"
#include "dispatcher_worker.hpp"
#include "drive_service.hpp"
#include "logger.hpp"
#include "monitor_service.hpp"
#include "ota.hpp"
#include "ota_service.hpp"
#include "system_service.hpp"
#include "timer.hpp"
#include "usb_device.hpp"

using namespace std::chrono_literals;

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Drive Lab", .level = espp::Logger::Verbosity::INFO});
  logger.info("Starting the Drive Lab example");

  // --- Standard USB services' engines -----------------------------------------
  // Every espp USB example serves system info + reboot (module 7), the heap /
  // task monitor (8), OTA (0) and core dump (4) next to its own protocol, so
  // the hosted system / OTA / coredump consoles and the Device Hub work
  // against it.
  espp::CoreDump core_dump({.log_level = espp::Logger::Verbosity::INFO});
  const std::string crash_report = core_dump.format_report();
  if (crash_report.empty())
    logger.info("Clean boot history (reset reason: {})",
                espp::CoreDump::reset_reason_name(espp::CoreDump::reset_reason()));
  else
    logger.error("Previous abnormal reset:\n{}", crash_report);
  espp::Ota ota({.reject_same_version = false, .log_level = espp::Logger::Verbosity::INFO});
  if (ota.is_pending_verify())
    logger.warn("This image is PENDING VERIFY (first boot after an OTA update): it rolls back on "
                "the next reset unless the host confirms it (MARK_VALID from the OTA console)");

  //! [differential drive example]
  // A 0.3 m wide base on 5 cm wheels: the planner limits it to 1 m/s and
  // 3 rad/s (1 m/s^2 driving, 2 m/s^2 stopping, planned every 20 ms), and each
  // wheel runs a PI speed loop around a simulated DC motor behind a 12 V driver
  // (DifferentialDrive::Config's defaults). For real wheels, set
  // .left_measure / .left_actuate / .right_measure / .right_actuate.
  espp::DifferentialDrive drive({
      .period = 0.001f, // 1 kHz wheel loops
      .geometry = {.wheel_radius = 0.05f, .track_width = 0.3f},
      .log_level = espp::Logger::Verbosity::INFO,
  });
  //! [differential drive example]

  // --- USB: vendor (WebUSB) + CDC (Web Serial), both carry the protocols -----
  espp::UsbDevice::Config usb_cfg;
  usb_cfg.manufacturer = "espp";
  usb_cfg.product = "espp Drive Lab";
#if CONFIG_EXAMPLE_USB_PORT_FULL_SPEED
  usb_cfg.port = 0;
#elif CONFIG_EXAMPLE_USB_PORT_HIGH_SPEED
  usb_cfg.port = 1;
#endif
  usb_cfg.log_level = espp::Logger::Verbosity::WARN;
  espp::UsbDevice::VendorFunction vendor;
  vendor.interface_name = "espp Drive Lab (WebUSB)";
  vendor.webusb = true;
  vendor.landing_page_url = "esp-cpp.github.io/espp/apps/drive_lab.html";
  usb_cfg.vendor = vendor;
  espp::UsbDevice::CdcFunction cdc;
  cdc.interface_name = "espp Drive Lab (CDC)";
  usb_cfg.cdc = cdc;
  espp::UsbDevice usb(usb_cfg);

  // Each transport's `send` is called from the dispatcher worker (replies) and
  // the loop timer (the telemetry stream); UsbDevice's write_*() do not
  // serialize writers, so each transport guards its own with a mutex. A frame
  // that does not fit the TX FIFO is dropped rather than waited on: the loop
  // must never stall on a host that stopped reading.
  std::mutex vendor_tx_mutex, cdc_tx_mutex;
  auto vendor_send = [&](std::span<const uint8_t> f) {
    std::lock_guard<std::mutex> lock(vendor_tx_mutex);
    if (usb.vendor_write_available() < f.size() || !usb.write_vendor(f))
      logger.warn_rate_limited("dropped a {}-byte vendor frame (TX backpressure)", f.size());
  };
  auto cdc_send = [&](std::span<const uint8_t> f) {
    std::lock_guard<std::mutex> lock(cdc_tx_mutex);
    if (usb.cdc_write_available() < f.size() || !usb.write_cdc(f))
      logger.warn_rate_limited("dropped a {}-byte CDC frame (TX backpressure)", f.size());
  };

  //! [drive service example]
  // One DriveService (and its telemetry module) per transport, both serving
  // the one base.
  espp::DriveService vendor_drive(
      drive, {.send = vendor_send, .log_level = espp::Logger::Verbosity::INFO});
  espp::DriveService cdc_drive(drive,
                               {.send = cdc_send, .log_level = espp::Logger::Verbosity::INFO});

  // The loop task: one step per millisecond, every sample to every service.
  // It starts once USB is up (see below); its log level is ERROR so a late
  // period is skipped quietly (a warning per missed period on a slow console
  // would itself keep the loop late).
  espp::Timer loop_timer(espp::Timer::AdvancedConfig{
      .period = 1ms,
      .callback = [&]() -> bool {
        const auto sample = drive.step();
        vendor_drive.on_sample(sample);
        cdc_drive.on_sample(sample);
        return false; // keep running
      },
      .auto_start = false,
      .task_config = {.name = "drive loop", .stack_size_bytes = 6 * 1024, .priority = 10},
      .log_level = espp::Logger::Verbosity::ERROR});
  //! [drive service example]

  // The standard services (system 7 / monitor 8 / OTA 0 / core dump 4), one per
  // transport through the same mutex-guarded senders.
  auto reboot_request = [&](espp::SystemService::RebootKind kind) {
    logger.warn("Host requested a {}; allowing it",
                kind == espp::SystemService::RebootKind::Bootloader ? "reboot into the bootloader"
                                                                    : "reboot");
    return true;
  };
  espp::SystemService vendor_system({.send = vendor_send,
                                     .on_reboot_request = reboot_request,
                                     .log_level = espp::Logger::Verbosity::INFO});
  espp::SystemService cdc_system({.send = cdc_send,
                                  .on_reboot_request = reboot_request,
                                  .log_level = espp::Logger::Verbosity::INFO});
  espp::MonitorService vendor_monitor(
      {.send = vendor_send,
       .task_config = {.name = "monitor_v", .stack_size_bytes = 6 * 1024},
       .log_level = espp::Logger::Verbosity::INFO});
  espp::MonitorService cdc_monitor(
      {.send = cdc_send,
       .task_config = {.name = "monitor_c", .stack_size_bytes = 6 * 1024},
       .log_level = espp::Logger::Verbosity::INFO});
  espp::OtaService vendor_ota(ota,
                              {.send = vendor_send, .log_level = espp::Logger::Verbosity::INFO});
  espp::OtaService cdc_ota(ota, {.send = cdc_send, .log_level = espp::Logger::Verbosity::INFO});
  espp::CoreDumpService vendor_coredump(
      core_dump, {.send = vendor_send, .log_level = espp::Logger::Verbosity::INFO});
  espp::CoreDumpService cdc_coredump(
      core_dump, {.send = cdc_send, .log_level = espp::Logger::Verbosity::INFO});

  // One bounded RX queue + worker task per transport, so request handling never
  // runs in the TinyUSB callback context. On an RX overflow the OTA service
  // aborts a transfer it owned.
  espp::DispatcherWorker vendor_link(
      {.send = vendor_send,
       .on_overflow = [&]() { vendor_ota.on_rx_overflow(); },
       .task_config = {.name = "drive_vendor", .stack_size_bytes = 8192}});
  espp::DispatcherWorker cdc_link({.send = cdc_send,
                                   .on_overflow = [&]() { cdc_ota.on_rx_overflow(); },
                                   .task_config = {.name = "drive_cdc", .stack_size_bytes = 8192}});
  vendor_link.register_module(vendor_drive);             // module 13 + its discovery metadata
  vendor_link.register_module(vendor_drive.telemetry()); // module 3: the base's signals
  cdc_link.register_module(cdc_drive);
  cdc_link.register_module(cdc_drive.telemetry());
  vendor_link.register_module(vendor_system);
  vendor_link.register_module(vendor_monitor);
  vendor_link.register_module(vendor_ota);
  vendor_link.register_module(vendor_coredump);
  cdc_link.register_module(cdc_system);
  cdc_link.register_module(cdc_monitor);
  cdc_link.register_module(cdc_ota);
  cdc_link.register_module(cdc_coredump);
  vendor_link.serve_discovery(usb_cfg.product);
  cdc_link.serve_discovery(usb_cfg.product);

  usb.set_vendor_receive_callback([&](std::span<const uint8_t> data) { vendor_link.push(data); });
  usb.set_cdc_receive_callback([&](std::span<const uint8_t> data) { cdc_link.push(data); });

  std::error_code usb_ec;
  if (!usb.initialize(usb_ec))
    logger.error("Failed to initialize USB device: {} - no host transport available",
                 usb_ec.message());
  else
    logger.info("Drive Lab ready. Connect the web app over WebUSB / Web Serial.");
  loop_timer.start();

  while (true) {
    std::this_thread::sleep_for(1s);
    const auto s = drive.last_sample();
    logger.debug("t {:.1f} s: v {:.2f} m/s, w {:.2f} rad/s, pose ({:.2f}, {:.2f}, {:.2f})", s.time,
                 s.linear, s.angular, s.x, s.y, s.heading);
  }
}
