#include <chrono>
#include <memory>
#include <thread>

#include "gamepad_state_formatters.hpp"
#include "logger.hpp"
#include "switch_pro_host.hpp"
#include "timer.hpp"
#include "usb_host.hpp"

using namespace std::chrono_literals;

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Switch Pro Host", .level = espp::Logger::Verbosity::INFO});
  logger.info("Starting the Switch Pro controller host example");

  //! [switch_pro_host example]
  // the Pro controller is a HID device: espp::UsbHost opens it and hands over
  // its INPUT reports; SwitchProHost runs the handshake and decodes them
  std::shared_ptr<espp::UsbHost::HidDevice> pad;
  std::unique_ptr<espp::SwitchProHost> switch_pro;
  std::mutex m;

  espp::UsbHost usb_host({
      .on_device_connected =
          [&](const std::shared_ptr<espp::UsbHost::HidDevice> &device) {
            const auto info = device->info();
            if (info.vid != espp::SwitchProHost::vid || info.pid != espp::SwitchProHost::pid)
              return;
            logger.info("Pro controller connected: '{}'", info.product);
            std::lock_guard<std::mutex> lk(m);
            pad = device;
            switch_pro = std::make_unique<espp::SwitchProHost>(espp::SwitchProHost::Config{
                .send_report =
                    [device](uint8_t report_id, std::span<const uint8_t> payload) {
                      std::error_code ec;
                      return device->send_output_report(report_id, payload, ec);
                    },
                .on_state =
                    [&](const espp::GamepadState &state) {
                      logger.info("{}", state);
                      // rumble with the triggers (ZL: the left grip, ZR: the right)
                      using A = espp::GamepadState::Axis;
                      using M = espp::RumbleState::Motor;
                      espp::RumbleState rumble;
                      rumble.set(M::Strong, state.axis(A::LeftTrigger) ? 160 : 0);
                      rumble.set(M::Weak, state.axis(A::RightTrigger) ? 160 : 0);
                      switch_pro->set_rumble(rumble);
                    },
                .on_ready = [&] { logger.info("Pro controller running"); },
                .player = 1,
                .log_level = espp::Logger::Verbosity::INFO,
            });
            device->set_input_callback([&](std::span<const uint8_t> report) {
              std::lock_guard<std::mutex> lk(m);
              if (switch_pro)
                switch_pro->on_input_report(report);
            });
            switch_pro->start();
          },
      .on_device_disconnected =
          [&](const std::shared_ptr<espp::UsbHost::HidDevice> &device) {
            std::lock_guard<std::mutex> lk(m);
            if (device == pad) {
              logger.info("Pro controller disconnected");
              switch_pro.reset();
              pad.reset();
            }
          },
      .log_level = espp::Logger::Verbosity::WARN,
  });
  std::error_code ec;
  if (!usb_host.initialize(ec)) {
    logger.error("Failed to initialize the USB host: {}", ec.message());
    return;
  }

  // SwitchProHost resends a handshake step whose reply is late: tick it
  espp::Timer ticker({.name = "switch_pro_host", .period = 20ms, .callback = [&]() {
                        std::lock_guard<std::mutex> lk(m);
                        if (switch_pro)
                          switch_pro->update();
                        return false; // keep running
                      }});
  //! [switch_pro_host example]

  while (true) {
    std::this_thread::sleep_for(1s);
  }
}
