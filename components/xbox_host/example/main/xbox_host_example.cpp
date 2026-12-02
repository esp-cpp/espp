#include <chrono>
#include <thread>

#include "gamepad_state_formatters.hpp"
#include "logger.hpp"
#include "usb_host.hpp"
#include "xbox_host.hpp"

using namespace std::chrono_literals;

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Xbox Host", .level = espp::Logger::Verbosity::INFO});
  logger.info("Starting the Xbox controller host example");

  //! [xbox_host example]
  // espp::UsbHost installs the USB Host Library (and runs its event task);
  // XboxHost registers its own client alongside it, so HID devices and Xbox
  // controllers can share the port
  espp::UsbHost usb_host({.log_level = espp::Logger::Verbosity::WARN});
  std::error_code ec;
  if (!usb_host.initialize(ec)) {
    logger.error("Failed to initialize the USB host: {}", ec.message());
    return;
  }

  using Controller = espp::XboxHost::Controller;
  espp::XboxHost xbox({
      .on_connected =
          [&](const std::shared_ptr<Controller> &c) {
            const auto &info = c->info();
            logger.info("{} controller connected: '{}' '{}' {:04x}:{:04x}, player {}",
                        espp::XboxHost::name(info.protocol), info.manufacturer, info.product,
                        info.vid, info.pid, c->player());
          },
      .on_disconnected =
          [&](const std::shared_ptr<Controller> &c) {
            logger.info("controller {:04x}:{:04x} disconnected", c->info().vid, c->info().pid);
          },
      .on_state =
          [&](const std::shared_ptr<Controller> &c, const espp::GamepadState &state) {
            logger.info("player {}: {}", c->player(), state);
            // rumble with the triggers: the left one drives the strong motor,
            // the right one the weak motor
            using A = espp::GamepadState::Axis;
            using M = espp::RumbleState::Motor;
            espp::RumbleState rumble;
            rumble.set(M::Strong, static_cast<uint8_t>(state.axis(A::LeftTrigger) >> 7));
            rumble.set(M::Weak, static_cast<uint8_t>(state.axis(A::RightTrigger) >> 7));
            c->set_rumble(rumble);
          },
      .log_level = espp::Logger::Verbosity::INFO,
  });
  if (!xbox.initialize(ec)) {
    logger.error("Failed to initialize the Xbox host: {}", ec.message());
    return;
  }
  //! [xbox_host example]

  while (true) {
    std::this_thread::sleep_for(1s);
  }
}
