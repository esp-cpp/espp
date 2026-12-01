// USB <-> CAN (TWAI) bridge example.
//
// Turns an ESP32-S3 into a WebUSB / Web Serial CAN interface: the hosted CAN
// console web app connects over the USB vendor interface and can
//   - send CAN frames (as a normal, ACK-ing bus participant — "master"), and
//   - inspect the bus (stream every received frame; in listen-only mode the
//     node is a passive sniffer that never ACKs/transmits).
//
// Both the vendor (WebUSB) and CDC (Web Serial) interfaces carry the SAME
// framed protocol (espp stream_frame codec, routed by an espp::DispatcherWorker
// per transport; this example owns module id 5 — see can_bridge_protocol.hpp),
// so the web app can connect over either transport. The system console/logs go
// to the separate built-in USB-Serial-JTAG. Wire the TX/RX GPIOs to a CAN
// transceiver (e.g. SN65HVD230) on a terminated bus.
//
// With CONFIG_CAN_BRIDGE_SIMULATED_NODE (menuconfig, or build with
// sdkconfig.defaults.simulated) the TWAI peripheral is replaced by an
// in-firmware simulated CANopen CiA 402 drive (simulated_can_bus.hpp /
// simulated_ds402_node.hpp), so the web apps can be exercised with no CAN
// hardware at all; the USB side and the bridge protocol are identical.

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include "sdkconfig.h"

#include "coredump.hpp"
#include "coredump_service.hpp"
#include "dispatcher_worker.hpp"
#include "logger.hpp"
#include "monitor_service.hpp"
#include "ota.hpp"
#include "ota_service.hpp"
#include "stream_frame.hpp"
#include "system_service.hpp"
#include "twai.hpp"
#include "usb_device.hpp"

#include "can_bridge_protocol.hpp"
#include "can_bridge_service.hpp"
#if CONFIG_CAN_BRIDGE_SIMULATED_NODE
#include "simulated_can_bus.hpp"
#endif

using namespace std::chrono_literals;
namespace sf = espp::stream_frame;

// The CAN bus the bridge drives: the TWAI peripheral, or (Kconfig) a simulated
// CANopen DS402 node that exposes the same interface.
#if CONFIG_CAN_BRIDGE_SIMULATED_NODE
using CanBus = can_bridge::SimulatedCanBus;
#else
using CanBus = espp::Twai;
#endif

// TWAI GPIOs — change to match your board / transceiver wiring.
static constexpr int kCanTxGpio = 17;
static constexpr int kCanRxGpio = 16;

// Dispatcher module id the bridge protocol is registered under (and stamped on
// every reply / CAN_RX frame). It is only a routing key: change this one
// constant to move the protocol; the hosted CAN console / DS402 panel find it
// through discovery (by can_bridge::kProtocol), whatever id is chosen.
static constexpr uint8_t kCanBridgeModule = can_bridge::kModuleId;

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "CAN Bridge", .level = espp::Logger::Verbosity::INFO});
  logger.info("Starting USB<->CAN bridge example");
#if CONFIG_CAN_BRIDGE_SIMULATED_NODE
  logger.info("SIMULATED bus: a CANopen DS402 node (id {}) answers instead of the TWAI peripheral",
              CONFIG_CAN_BRIDGE_SIMULATED_NODE_ID);
#endif

  // --- USB: vendor (WebUSB) for the framed protocol + CDC for the console ----
  espp::UsbDevice::Config usb_cfg;
  usb_cfg.manufacturer = "espp";
  usb_cfg.product = "espp CAN Bridge";
  usb_cfg.log_level = espp::Logger::Verbosity::WARN;
  espp::UsbDevice::VendorFunction vendor;
  vendor.interface_name = "espp CAN Bridge (WebUSB)";
  vendor.webusb = true;
  vendor.landing_page_url = "esp-cpp.github.io/espp/apps/can_bridge_console.html";
  usb_cfg.vendor = vendor;
  // The CDC interface carries the SAME framed protocol as the vendor interface,
  // so the web app can connect over Web Serial as well as WebUSB. (The system
  // console/logs go to the built-in USB-Serial-JTAG, kept separate — see
  // sdkconfig.defaults.)
  espp::UsbDevice::CdcFunction cdc;
  cdc.interface_name = "espp CAN Bridge (CDC)";
  usb_cfg.cdc = cdc;
  espp::UsbDevice usb(usb_cfg);

  // Device -> host sends come from THREE tasks (each transport's dispatcher
  // worker replying to requests, and the TWAI receive task streaming frames),
  // so serialize them.
  enum class Transport { Vendor, Cdc };
  std::mutex tx_mutex;
  // All device->host writes (request replies, streamed CAN_RX frames, AND
  // discovery replies) go through this one tx_mutex-guarded helper so the
  // concurrent senders never write the TinyUSB FIFO at once.
  auto send_to = [&](Transport dest, std::span<const uint8_t> bytes) {
    std::lock_guard<std::mutex> lock(tx_mutex);
    // write_vendor/write_cdc are all-or-nothing (no truncated frame): they
    // bounded-wait (~250 ms) for the host to drain the TX FIFO, then return
    // false and drop the WHOLE frame if it still does not fit / the host is
    // disconnected. We send from ordinary tasks (dispatcher workers + TWAI
    // receive task), not the TinyUSB callback, so the drain-wait path applies.
    // For a best-effort CAN monitor a drop is acceptable; surface it
    // rate-limited rather than silently discarding a reply/CAN_RX frame.
    const bool ok = (dest == Transport::Cdc) ? usb.write_cdc(bytes) : usb.write_vendor(bytes);
    if (!ok)
      logger.warn_rate_limited("dropped a {}-byte frame (USB TX backpressure or disconnect)",
                               bytes.size());
  };
  // The CAN bridge protocol (can_bridge_service.hpp): request replies always
  // go back on the transport the request arrived on (the handler takes that
  // transport's `send`, see the per-worker registration below); frames
  // received on the bus (CAN_RX, from the bus receive task) go to whichever
  // transport the host last sent a request on -- only one is connected at a
  // time.
  can_bridge::CanBridgeService<CanBus> bridge({.configure_bus = [](CanBus::Config &cfg) {
    cfg.tx_gpio = kCanTxGpio;
    cfg.rx_gpio = kCanRxGpio;
#if CONFIG_CAN_BRIDGE_SIMULATED_NODE
    cfg.node_id = CONFIG_CAN_BRIDGE_SIMULATED_NODE_ID;
#endif
  }});

  // Vendor (WebUSB) and CDC (Web Serial) are independent byte streams, so each
  // gets its OWN DispatcherWorker: one bounded RX queue + worker task feeding
  // one Dispatcher (one parser), so a frame split across reads on one
  // transport is never stitched onto bytes from the other, and the handler
  // (transmit() can block up to its timeout) never runs in the TinyUSB
  // callback context. On an RX overflow each worker resynchronizes its own
  // parser.
  // --- Standard USB services' engines -----------------------------------------
  // Every espp USB example serves system info + reboot (module 7), the heap /
  // task monitor (8), OTA (0) and core dump (4) next to its own protocol, so
  // the hosted system / OTA / coredump consoles and the Device Hub work
  // against it. A panic core-dumps to the `coredump` partition and is
  // reported on the next boot; OTA rollback confirmation is host-driven.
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

  // The standard services, one per transport, all sending through send_to (so
  // they share the tx_mutex with the CAN_RX stream and the bridge replies).
  // A reboot takes the bus down first so the controller never reboots while
  // transmitting.
  auto vendor_send = [&](std::span<const uint8_t> f) { send_to(Transport::Vendor, f); };
  auto cdc_send = [&](std::span<const uint8_t> f) { send_to(Transport::Cdc, f); };
  auto reboot_request = [&](espp::SystemService::RebootKind kind) {
    logger.warn("Host requested a {}; stopping the CAN bus and allowing it",
                kind == espp::SystemService::RebootKind::Bootloader ? "reboot into the bootloader"
                                                                    : "reboot");
    bridge.stop_bus();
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

  // On an RX overflow the OTA service aborts a transfer it owned and tells the
  // host (an OTA image with dropped bytes is unusable).
  espp::DispatcherWorker vendor_link(
      {.send = vendor_send,
       .on_overflow = [&]() { vendor_ota.on_rx_overflow(); },
       .task_config = {.name = "can_bridge_vendor", .stack_size_bytes = 8192}});
  espp::DispatcherWorker cdc_link(
      {.send = cdc_send,
       .on_overflow = [&]() { cdc_ota.on_rx_overflow(); },
       .task_config = {.name = "can_bridge_cdc", .stack_size_bytes = 8192}});
  vendor_link.register_module(vendor_system);
  vendor_link.register_module(vendor_monitor);
  vendor_link.register_module(vendor_ota);
  vendor_link.register_module(vendor_coredump);
  cdc_link.register_module(cdc_system);
  cdc_link.register_module(cdc_monitor);
  cdc_link.register_module(cdc_ota);
  cdc_link.register_module(cdc_coredump);
  // Advertise the CAN-bridge module for capability discovery so the browser
  // Device Hub can list and link it. The handler is registered on each worker
  // with THAT worker's sender captured, so replies go back on the stream the
  // request came from.
  const espp::Dispatcher::ModuleInfo can_info{.name = "CAN Bridge",
                                              .app = "can_bridge_console.html",
                                              .description =
                                                  "Raw CAN 2.0 bridge (WebUSB / Web Serial)",
                                              .protocol = can_bridge::kProtocol,
                                              .protocol_version = can_bridge::kProtocolVersion};
  for (auto *link : {&vendor_link, &cdc_link}) {
    link->register_module(
        kCanBridgeModule,
        [&, send = link->sender()](const sf::Frame &f) { bridge.handle(f, send); }, can_info);
    link->serve_discovery(usb_cfg.product);
  }

  // --- USB RX plumbing: the TinyUSB callbacks just queue for the workers -----
  usb.set_vendor_receive_callback([&](std::span<const uint8_t> data) { vendor_link.push(data); });
  usb.set_cdc_receive_callback([&](std::span<const uint8_t> data) { cdc_link.push(data); });

  std::error_code usb_ec;
  const bool usb_ok = usb.initialize(usb_ec);
  if (!usb_ok)
    logger.error("Failed to initialize USB device: {} — no host transport available",
                 usb_ec.message());

  if (usb_ok) {
    logger.info("CAN bridge ready. Connect the CAN console web app over WebUSB / Web Serial.");
    logger.info("Bus starts stopped; the host sets baudrate/mode (SET_CONFIG) then START.");
  }

  // Idle; all work happens in the bus receive task and the dispatcher workers.
  while (true) {
    std::this_thread::sleep_for(1s);
  }
}
