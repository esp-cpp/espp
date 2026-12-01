// The virtual gamepad map device (virtual/virtual_gamepad_map.hpp): the
// gamepad map web app example's device side on one thread, driven byte for
// byte the way the Gamepad Map console drives a device -- discovery, GET_INFO,
// SET_MAP for the connected controller changing the map its input goes
// through, LIST_PROFILES / ERASE_PROFILE, TEST_RUMBLE, and the INPUT stream.

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <doctest/doctest.h>

#include "detail/gamepad_map_protocol.hpp"
#include "virtual_gamepad_map.hpp"

namespace proto = espp::detail::gamepad_map_protocol;
namespace sf = espp::stream_frame;
using namespace std::chrono_literals;
using B = espp::GamepadState::Button;
using A = espp::GamepadState::Axis;
using Rule = espp::GamepadMapRule;
using Type = proto::Type;

namespace {

std::filesystem::path temp_store(const char *name) {
  auto p = std::filesystem::temp_directory_path() / name;
  std::filesystem::remove(p);
  return p;
}

struct Host {
  explicit Host(const char *store)
      : device({.profiles_file = temp_store(store)}) {}
  espp::VirtualGamepadMap device;
  sf::StreamParser parser;

  std::vector<sf::Frame> received() { return parser.feed(device.take_output()); }
  std::vector<sf::Frame> send(Type type, const std::vector<uint8_t> &payload = {}) {
    device.feed(proto::build_frame(type, payload));
    return received();
  }
  std::optional<sf::Frame> reply(Type type, const std::vector<uint8_t> &payload = {}) {
    auto frames = send(type, payload);
    if (frames.size() != 1)
      return std::nullopt;
    return frames.front();
  }
};

proto::Target controller_target() {
  return {.profile = true,
          .vid = espp::VirtualGamepadMap::kVid,
          .pid = espp::VirtualGamepadMap::kPid,
          .name = espp::VirtualGamepadMap::kName};
}

} // namespace

TEST_CASE("discovery lists the gamepad map module with the device name") {
  Host host("vgm_discovery.bin");
  host.device.feed(sf::build_frame(false, espp::Dispatcher::kDiscoveryModule,
                                   static_cast<uint8_t>(espp::Dispatcher::Discovery::ListModules),
                                   {}));
  const auto frames = host.received();
  REQUIRE(frames.size() == 1);
  const std::string payload(frames[0].payload.begin(), frames[0].payload.end());
  CHECK(payload.find("Virtual gamepad map device") != std::string::npos);
  CHECK(payload.find("gamepad_map_console.html") != std::string::npos);
}

TEST_CASE("GET_INFO names the virtual controller") {
  Host host("vgm_info.bin");
  const auto f = host.reply(Type::GetInfo);
  REQUIRE(f);
  CHECK(f->type == static_cast<uint8_t>(Type::Info));
  const auto info = proto::decode_info(f->payload);
  REQUIRE(info);
  REQUIRE(info->controller);
  CHECK(info->controller->vid == espp::VirtualGamepadMap::kVid);
  CHECK(info->controller->name == espp::VirtualGamepadMap::kName);
  CHECK_FALSE(info->controller->has_profile);
  CHECK(info->test_rumble);
}

TEST_CASE("the input goes through the map; SET_MAP for the controller changes it at once") {
  Host host("vgm_map.bin");
  host.device.set_button(B::South, true);
  host.device.tick(10ms);
  CHECK(host.device.last_mapped().pressed(B::South));
  CHECK_FALSE(host.device.last_mapped().pressed(B::East));

  espp::GamepadMap swap;
  swap.rules = {Rule::button(B::South, B::East), Rule::axis(A::LeftX, A::LeftX, -100)};
  const auto ok = host.reply(Type::SetMap, proto::encode_set_map(controller_target(), swap));
  REQUIRE(ok);
  CHECK(ok->type == static_cast<uint8_t>(Type::Ok));
  CHECK(host.device.active_map().rules.size() == 2);

  host.device.set_axis(A::LeftX, 10000);
  host.device.tick(10ms);
  CHECK_FALSE(host.device.last_mapped().pressed(B::South));
  CHECK(host.device.last_mapped().pressed(B::East));
  CHECK(host.device.last_raw().axis(A::LeftX) == 10000);
  CHECK(host.device.last_mapped().axis(A::LeftX) == -10000); // inverted

  // the profile is listed, and erasing it gives the controller the default map back
  const auto list = host.reply(Type::ListProfiles);
  REQUIRE(list);
  CHECK(list->type == static_cast<uint8_t>(Type::Profiles));
  const auto erased =
      host.reply(Type::EraseProfile, proto::encode_erase_profile(espp::VirtualGamepadMap::kVid,
                                                                 espp::VirtualGamepadMap::kPid,
                                                                 espp::VirtualGamepadMap::kName));
  REQUIRE(erased);
  CHECK(erased->type == static_cast<uint8_t>(Type::Ok));
  host.device.tick(10ms);
  CHECK(host.device.last_mapped().pressed(B::South));
  CHECK(host.device.last_mapped().axis(A::LeftX) == 10000);
}

TEST_CASE("an invalid map is refused with an ERROR") {
  Host host("vgm_invalid.bin");
  espp::GamepadMap bad;
  bad.left_deadzone_percent = 99; // over MAX_DEADZONE_PERCENT
  const auto f = host.reply(Type::SetMap, proto::encode_set_map(controller_target(), bad));
  REQUIRE(f);
  CHECK(f->type == static_cast<uint8_t>(Type::Error));
}

TEST_CASE("TEST_RUMBLE reaches the device") {
  Host host("vgm_rumble.bin");
  espp::RumbleOptions r;
  r.strength_percent = 50;
  const auto f = host.reply(Type::TestRumble, proto::encode_test_rumble(r));
  REQUIRE(f);
  CHECK(f->type == static_cast<uint8_t>(Type::Ok));
  CHECK(host.device.rumble_tests() == 1);
  CHECK(host.device.last_test_rumble().strength_percent == 50);
}

TEST_CASE("SET_STREAM streams INFO then INPUT events with the moving demo stick") {
  Host host("vgm_stream.bin");
  const auto ok = host.reply(Type::SetStream, proto::encode_set_stream(true, 20));
  REQUIRE(ok);
  std::vector<proto::Input> inputs;
  bool info = false;
  for (int i = 0; i < 30; i++) { // ~300 ms of real time (the stream period is wall-clock)
    host.device.tick(100ms);     // 3 s of demo motion
    for (const auto &f : host.received()) {
      if (f.type == static_cast<uint8_t>(Type::Info))
        info = true;
      if (f.type == static_cast<uint8_t>(Type::Input))
        if (auto in = proto::decode_input(f.payload))
          inputs.push_back(*in);
    }
    std::this_thread::sleep_for(10ms);
  }
  CHECK(info);
  REQUIRE(inputs.size() >= 5);
  CHECK(inputs.front().connected);
  bool moved = false;
  for (const auto &in : inputs)
    moved = moved || in.raw.axis(A::LeftX) != inputs.front().raw.axis(A::LeftX);
  CHECK(moved);
  // SET_STREAM 0 stops it
  host.reply(Type::SetStream, proto::encode_set_stream(false, 20));
  std::this_thread::sleep_for(30ms);
  host.device.tick(10ms);
  CHECK(host.received().empty());
}
