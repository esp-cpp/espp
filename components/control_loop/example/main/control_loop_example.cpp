// Control Lab example: a control loop you tune from the browser.
//
// Runs an espp::ControlLoop at 1 kHz -- a PI speed loop around a simulated
// brushed DC motor behind a 12 V driver, following a square wave -- and serves
// it to the hosted Control Lab web app (control_lab.html) over USB, on the
// vendor (WebUSB) OR CDC (Web Serial) interface, through
// espp::ControlLoopService (protocol: control_loop_protocol.hpp, dispatcher
// module 12) and its espp::Telemetry (module 3: the loop's signals, which the
// Serial Plotter can plot too). From the web app you can switch between PID,
// ADRC and open loop, tune their parameters, change the reference, replace the
// plant (any espp.plant/1 spec: a transfer function, a state-space model, a DC
// motor, ...), push a disturbance into it, and watch the response live.
//
// The plant is simulated, so the example needs no hardware. To tune a real
// loop instead, give the ControlLoop `measure` and `actuate` callbacks (read
// your sensor, drive your actuator): the web app then tunes the controller and
// the reference, and hides the plant editor.
//
// The system console / logs go to UART0.

#include <chrono>
#include <cstdint>
#include <mutex>
#include <span>
#include <string>
#include <thread>

#include "control_loop.hpp"
#include "control_loop_service.hpp"
#include "coredump.hpp"
#include "coredump_service.hpp"
#include "dispatcher_worker.hpp"
#include "logger.hpp"
#include "monitor_service.hpp"
#include "ota.hpp"
#include "ota_service.hpp"
#include "system_service.hpp"
#include "timer.hpp"
#include "usb_device.hpp"

using namespace std::chrono_literals;

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Control Lab", .level = espp::Logger::Verbosity::INFO});
  logger.info("Starting the Control Lab example");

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

  //! [control loop example]
  // A PI speed loop around a simulated brushed DC motor (volts in, rad/s out)
  // behind a 12 V driver, with a noisy, quantized speed measurement. For a
  // real motor, set .measure / .actuate instead of .plant.
  espp::ControlLoop loop({
      .period = 0.001f, // 1 kHz
      .controller = {.type = espp::ControlLoop::ControllerType::Pid,
                     .pid = {.kp = 50.0f,
                             .ki = 150.0f,
                             .kd = 0.0f,
                             .integrator_min = -12.0f,
                             .integrator_max = 12.0f,
                             .output_min = -12.0f,
                             .output_max = 12.0f},
                     .adrc_first_order = {.b0 = 0.2f,
                                          .controller_bandwidth = 6.0f,
                                          .observer_bandwidth = 20.0f,
                                          .output_min = -12.0f,
                                          .output_max = 12.0f}},
      .reference = {.waveform = espp::ControlLoop::Waveform::Square,
                    .offset = 0.0f,
                    .amplitude = 0.5f,
                    .period = 4.0f,
                    .delay = 0.5f},
      .plant = {.model = espp::Plant::Model::dc_motor(/*inertia*/ 0.01f, /*damping*/ 0.1f,
                                                      /*motor_constant*/ 0.01f,
                                                      /*resistance*/ 1.0f, /*inductance*/ 0.5f),
                .effects = {.input_min = -12.0f,
                            .input_max = 12.0f,
                            .noise = 0.002f,
                            .quantization = 0.001f}},
      .input = {"voltage", "V"},
      .output = {"speed", "rad/s"},
      .log_level = espp::Logger::Verbosity::INFO,
  });
  //! [control loop example]

  // --- USB: vendor (WebUSB) + CDC (Web Serial), both carry the protocols -----
  espp::UsbDevice::Config usb_cfg;
  usb_cfg.manufacturer = "espp";
  usb_cfg.product = "espp Control Lab";
#if CONFIG_EXAMPLE_USB_PORT_FULL_SPEED
  usb_cfg.port = 0;
#elif CONFIG_EXAMPLE_USB_PORT_HIGH_SPEED
  usb_cfg.port = 1;
#endif
  usb_cfg.log_level = espp::Logger::Verbosity::WARN;
  espp::UsbDevice::VendorFunction vendor;
  vendor.interface_name = "espp Control Lab (WebUSB)";
  vendor.webusb = true;
  vendor.landing_page_url = "esp-cpp.github.io/espp/apps/control_lab.html";
  usb_cfg.vendor = vendor;
  espp::UsbDevice::CdcFunction cdc;
  cdc.interface_name = "espp Control Lab (CDC)";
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

  //! [control loop service example]
  // One ControlLoopService (and its telemetry module) per transport, both
  // serving the one loop.
  espp::ControlLoopService vendor_lab(
      loop, {.send = vendor_send, .log_level = espp::Logger::Verbosity::INFO});
  espp::ControlLoopService cdc_lab(loop,
                                   {.send = cdc_send, .log_level = espp::Logger::Verbosity::INFO});

  // The loop task: one step per millisecond, every sample to every service
  // (each streams the ones its host asked for). It starts once USB is up (see
  // below). The timer waits on the 1 ms FreeRTOS tick: the simulated plant runs
  // on the loop's own clock, so tick jitter does not change its response, but a
  // real loop that needs a precise rate should step from an
  // espp::HighResolutionTimer. Its log level is ERROR: a late period (e.g. while
  // the host is attaching) is skipped quietly, since a warning per missed
  // period on a slow console would itself keep the loop late.
  espp::Timer loop_timer(espp::Timer::AdvancedConfig{
      .period = 1ms,
      .callback = [&]() -> bool {
        const auto sample = loop.step();
        vendor_lab.on_sample(sample);
        cdc_lab.on_sample(sample);
        return false; // keep running
      },
      .auto_start = false,
      .task_config = {.name = "control loop", .stack_size_bytes = 6 * 1024, .priority = 10},
      .log_level = espp::Logger::Verbosity::ERROR});
  //! [control loop service example]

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
       .task_config = {.name = "lab_vendor", .stack_size_bytes = 8192}});
  espp::DispatcherWorker cdc_link({.send = cdc_send,
                                   .on_overflow = [&]() { cdc_ota.on_rx_overflow(); },
                                   .task_config = {.name = "lab_cdc", .stack_size_bytes = 8192}});
  vendor_link.register_module(vendor_lab);             // module 12 + its discovery metadata
  vendor_link.register_module(vendor_lab.telemetry()); // module 3: the loop's signals
  cdc_link.register_module(cdc_lab);
  cdc_link.register_module(cdc_lab.telemetry());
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
    logger.info("Control Lab ready. Connect the web app over WebUSB / Web Serial.");
  loop_timer.start();

  while (true) {
    std::this_thread::sleep_for(1s);
    const auto s = loop.last_sample();
    logger.debug("t {:.1f} s: reference {:.3f}, speed {:.3f} rad/s, {:.2f} V", s.time, s.reference,
                 s.measurement, s.output);
  }
}
