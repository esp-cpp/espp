// Host-buildable unit tests for the Switch 2 rumble decoder
// (switch2_pro_rumble.hpp). No ESP-IDF headers required.
//
// From the repository root:
//   ./run_host_tests.sh switch2_pro_rumble_host_test

#include <array>
#include <cstdint>
#include <vector>

#include <doctest/doctest.h>

#include "switch2_pro_rumble.hpp"

using espp::switch2::decode_rumble;
using espp::switch2::Pro2Rumble;

namespace {
constexpr size_t kLeft = 1;
constexpr size_t kRight = 17;

// Pack one 5-byte group: 10-bit frequency and strength of the high band, then of
// the low band (the same layout as EncodeHDRumble in SDL's Switch 2 driver).
std::array<uint8_t, 5> group(uint16_t low, uint16_t high, uint16_t low_freq = 0x112,
                             uint16_t high_freq = 0x187) {
  return {static_cast<uint8_t>(high_freq), static_cast<uint8_t>((high_freq >> 8) | (high << 2)),
          static_cast<uint8_t>((high >> 6) | (low_freq << 4)),
          static_cast<uint8_t>((low_freq >> 4) | (low << 6)), static_cast<uint8_t>(low >> 2)};
}

// Write one side (its header byte, then its groups) into a console write.
void put_side(std::vector<uint8_t> &write, size_t offset,
              const std::vector<std::array<uint8_t, 5>> &groups, uint8_t counter = 0) {
  write[offset++] = static_cast<uint8_t>(0x40 | (groups.size() << 4) | counter);
  for (const auto &g : groups)
    for (uint8_t b : g)
      write[offset++] = b;
}
} // namespace

TEST_CASE("decodes a write captured from a real Switch 2") {
  std::vector<uint8_t> write(42, 0);
  const std::array<uint8_t, 6> side = {0x57, 0x72, 0xf9, 0x50, 0xd9, 0x04};
  for (size_t i = 0; i < side.size(); i++)
    write[kLeft + i] = write[kRight + i] = side[i];
  const auto rumble = decode_rumble(write);
  REQUIRE(rumble);
  CHECK(*rumble == Pro2Rumble{.left = {.low = 19, .high = 62}, .right = {.low = 19, .high = 62}});
}

TEST_CASE("every strength survives, whatever the frequencies") {
  int wrong = 0;
  for (uint16_t v = 0; v < 1024; v++) {
    const auto other = static_cast<uint16_t>(1023 - v);
    for (uint16_t freq : std::array<uint16_t, 3>{0x000, 0x155, 0x3ff}) {
      std::vector<uint8_t> write(42, 0);
      put_side(write, kLeft, {group(v, other, freq, freq)});
      put_side(write, kRight, {group(other, v, freq, freq)});
      const auto rumble = decode_rumble(write);
      const Pro2Rumble expected{.left = {.low = v, .high = other},
                                .right = {.low = other, .high = v}};
      wrong += !rumble || *rumble != expected;
    }
  }
  CHECK(wrong == 0);
}

TEST_CASE("reports the strongest group in use, without mixing groups") {
  std::vector<uint8_t> write(42, 0);
  put_side(write, kLeft, {group(10, 300), group(200, 20)});
  put_side(write, kRight, {group(1, 2), group(3, 4), group(500, 600)});
  const auto rumble = decode_rumble(write);
  REQUIRE(rumble);
  CHECK(rumble->left == Pro2Rumble::Side{.low = 10, .high = 300});
  CHECK(rumble->right == Pro2Rumble::Side{.low = 500, .high = 600});

  SUBCASE("and ignores bytes past them") {
    write[kRight] = 0x50; // only the first group is in use
    const auto first_only = decode_rumble(write);
    REQUIRE(first_only);
    CHECK(first_only->right == Pro2Rumble::Side{.low = 1, .high = 2});
  }
}

TEST_CASE("the header's counter does not matter") {
  for (uint8_t counter = 0; counter < 16; counter++) {
    std::vector<uint8_t> write(42, 0);
    put_side(write, kLeft, {group(7, 8)}, counter);
    const auto rumble = decode_rumble(write);
    REQUIRE(rumble);
    CHECK(rumble->left == Pro2Rumble::Side{.low = 7, .high = 8});
    CHECK(rumble->right == Pro2Rumble::Side{});
  }
}

TEST_CASE("a stop is reported as zero strength, not as missing data") {
  std::vector<uint8_t> write(42, 0);
  put_side(write, kLeft, {group(0, 0)});
  put_side(write, kRight, {group(0, 0)});
  const auto rumble = decode_rumble(write);
  REQUIRE(rumble);
  CHECK(*rumble == Pro2Rumble{});
}

TEST_CASE("to_levels() scales the stronger side of each band to 0..255") {
  using Levels = Pro2Rumble::Levels;
  CHECK(Pro2Rumble{}.to_levels() == Levels{});
  CHECK(Pro2Rumble{.left = {.low = 1023, .high = 4}, .right = {.low = 100, .high = 1023}}
            .to_levels() == Levels{.strong = 255, .weak = 255});
  CHECK(Pro2Rumble{.left = {.low = 400, .high = 40}, .right = {.low = 8, .high = 80}}.to_levels() ==
        Levels{.strong = 100, .weak = 20});
}

TEST_CASE("a header with no groups is missing data, not a stop") {
  std::vector<uint8_t> write(42, 0);
  put_side(write, kLeft, {});     // 0x40
  put_side(write, kRight, {}, 7); // 0x47
  CHECK_FALSE(decode_rumble(write));
}

TEST_CASE("writes without rumble data are ignored") {
  // a plain command on 0x0016: 33 zero bytes, then the command header
  std::vector<uint8_t> command(33, 0);
  command.insert(command.end(), {0x15, 0x91, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00});
  CHECK_FALSE(decode_rumble(command));

  CHECK_FALSE(decode_rumble({}));
  std::vector<uint8_t> truncated(32, 0);
  put_side(truncated, kLeft, {group(100, 100)});
  CHECK_FALSE(decode_rumble(truncated));
}

TEST_CASE("the rumble in front of a command on 0x0016 is decoded") {
  std::vector<uint8_t> write(33, 0);
  put_side(write, kLeft, {group(40, 50)});
  put_side(write, kRight, {group(60, 70)});
  write.insert(write.end(), {0x09, 0x91, 0x01, 0x07, 0x00, 0x08, 0x00, 0x00});
  const auto rumble = decode_rumble(write);
  REQUIRE(rumble);
  CHECK(*rumble == Pro2Rumble{.left = {.low = 40, .high = 50}, .right = {.low = 60, .high = 70}});
}
