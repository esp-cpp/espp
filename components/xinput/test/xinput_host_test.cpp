// Host-buildable unit tests for the espp X-Input (Xbox 360) helpers in
// include/xinput.hpp: the 20-byte input report (packed by a device, parsed by a
// host), the rumble / LED reports and the interface + XID + endpoint descriptor
// builder. No ESP-IDF / TinyUSB headers required.
//
// From the repository root:
//   ./run_host_tests.sh xinput_host_test

#include <cstdio>

#include <doctest/doctest.h>

#include "xinput.hpp"

using namespace espp::xinput;

static int16_t rd16(const std::array<uint8_t, kReportInSize> &r, size_t i) {
  return static_cast<int16_t>(r[i] | (r[i + 1] << 8));
}

TEST_CASE("input report packing") {
  GamepadState s;
  s.set(Button::A, true);
  s.set(Button::DpadUp, true);
  CHECK((s.get(Button::A) && s.get(Button::DpadUp) && !s.get(Button::B)));
  s.left_trigger = 200;
  s.right_trigger = 50;
  s.lx = 1000;
  s.ly = -2000;
  s.rx = 32767;
  s.ry = -32768;
  const auto r = s.report();
  CHECK(r.size() == 20);
  CHECK((r[0] == 0x00 && r[1] == 0x14)); // type + length
  CHECK(r[2] == 0x01);                   // dpad-up -> byte2 bit0
  CHECK(r[3] == 0x10);                   // A -> byte3 bit4
  CHECK((r[4] == 200 && r[5] == 50));    // triggers
  CHECK((rd16(r, 6) == 1000 && rd16(r, 8) == -2000));
  CHECK((rd16(r, 10) == 32767 && rd16(r, 12) == -32768));
  for (size_t i = 14; i < 20; ++i)
    CHECK(r[i] == 0);

  // clearing a button
  s.set(Button::A, false);
  CHECK(s.report()[3] == 0x00);
}

TEST_CASE("descriptor builder (itf 3, string 5, IN 0x82, OUT 0x03)") {
  const auto d = interface_descriptor(3, 5, 0x82, 0x03);
  CHECK((d.size() == kInterfaceDescriptorLen && d.size() == 40));
  // interface descriptor
  CHECK((d[0] == 0x09 && d[1] == 0x04 && d[2] == 3 && d[4] == 0x02));
  CHECK((d[5] == kInterfaceClass && d[6] == kInterfaceSubClass && d[7] == kInterfaceProtocol));
  CHECK(d[8] == 5);
  // XID blob, with the IN (d[15]) and OUT (d[22]) endpoint addresses patched in
  CHECK((d[9] == 0x11 && d[10] == 0x21 && d[15] == 0x82 && d[16] == 0x14));
  CHECK((d[22] == 0x03 && d[23] == 0x08));
  // IN endpoint (interrupt, size 32)
  CHECK((d[26] == 0x07 && d[27] == 0x05 && d[28] == 0x82 && d[29] == 0x03 && d[30] == kEpSize));
  // OUT endpoint
  CHECK((d[33] == 0x07 && d[34] == 0x05 && d[35] == 0x03 && d[36] == 0x03 && d[37] == kEpSize));
}

TEST_CASE("rumble reports from the host") {
  {
    const uint8_t rumble[8] = {0x00, 0x08, 0x00, 0xC8, 0x40, 0x00, 0x00, 0x00};
    const auto decoded = decode_rumble(rumble);
    CHECK((decoded.has_value() && decoded->left == 0xC8 && decoded->right == 0x40));
    const uint8_t stop[8] = {0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CHECK(decode_rumble(stop) == Rumble{});
    const uint8_t led[3] = {0x01, 0x03, 0x06}; // LED ring: not rumble
    CHECK(!decode_rumble(led).has_value());
    const uint8_t short_report[4] = {0x00, 0x08, 0x00, 0xFF};
    CHECK(!decode_rumble(short_report).has_value());
  }
}

TEST_CASE("a host parses a controller's input report") {
  GamepadState s;
  s.set(Button::B, true);
  s.set(Button::Guide, true);
  s.set(Button::DpadLeft, true);
  s.left_trigger = 17;
  s.right_trigger = 255;
  s.lx = -32768;
  s.ly = 12345;
  s.rx = 1;
  s.ry = -1;
  const auto r = s.report();
  const auto parsed = parse_report(r);
  REQUIRE(parsed.has_value());
  CHECK(parsed->buttons == s.buttons);
  CHECK((parsed->left_trigger == 17 && parsed->right_trigger == 255));
  CHECK((parsed->lx == -32768 && parsed->ly == 12345 && parsed->rx == 1 && parsed->ry == -1));
  CHECK((parsed->get(Button::B) && parsed->get(Button::Guide) && parsed->get(Button::DpadLeft)));

  // other messages on the IN endpoint are not input reports
  const uint8_t led_status[3] = {0x01, 0x03, 0x06};
  CHECK(!parse_report(led_status).has_value());
  const uint8_t too_short[8] = {0x00, 0x14, 0, 0, 0, 0, 0, 0};
  CHECK(!parse_report(too_short).has_value());
}

TEST_CASE("a host builds rumble and LED reports") {
  const auto rumble = rumble_report(Rumble{0xC8, 0x40});
  CHECK(rumble == std::array<uint8_t, 8>{0x00, 0x08, 0x00, 0xC8, 0x40, 0x00, 0x00, 0x00});
  // what the device side decodes
  CHECK(decode_rumble(rumble) == Rumble{0xC8, 0x40});

  CHECK(led_report(Led::Player2) == std::array<uint8_t, 3>{0x01, 0x03, 0x07});
  CHECK(player_led(1) == Led::Player1);
  CHECK(player_led(4) == Led::Player4);
  CHECK(player_led(0) == Led::Off);
  CHECK(player_led(5) == Led::Off);
}
