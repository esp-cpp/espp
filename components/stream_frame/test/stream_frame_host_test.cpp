// Host tests for the espp stream_frame codec (v2), written with doctest. Each
// TEST_CASE documents one behaviour of the frame format or the parser.
//
// Build and run with the other host tests:
//   cmake -S test -B build/test && cmake --build build/test -j
//   ctest --test-dir build/test -L stream_frame --output-on-failure
// or run the binary directly for doctest's options, e.g.
//   build/test/components_stream_frame_test/stream_frame_host_test -s
//
// No ESP-IDF headers required.

#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>

#include "stream_frame.hpp"

namespace sf = espp::stream_frame;

namespace {
std::span<const uint8_t> as_bytes(std::string_view s) {
  return {reinterpret_cast<const uint8_t *>(s.data()), s.size()};
}

// Feed `stream` to `parser` one byte at a time and collect every frame.
std::vector<sf::Frame> feed_bytewise(sf::StreamParser &parser, const std::vector<uint8_t> &stream) {
  std::vector<sf::Frame> frames;
  for (const uint8_t byte : stream) {
    auto out = parser.feed(std::span<const uint8_t>(&byte, 1));
    frames.insert(frames.end(), out.begin(), out.end());
  }
  return frames;
}
} // namespace

TEST_CASE("crc32 is the standard CRC-32 and can be chained") {
  CHECK(sf::crc32(as_bytes("123456789")) == 0xCBF43926u); // the standard check value
  CHECK(sf::crc32({}) == 0u);
  CHECK(sf::crc32(as_bytes("abc")) == 0x352441C2u);
  // passing the CRC of a prefix continues it over the rest
  const uint32_t first = sf::crc32(as_bytes("12345"));
  CHECK(sf::crc32(as_bytes("6789"), first) == 0xCBF43926u);
}

TEST_CASE("the flags byte carries the protocol version and the reply bit") {
  const uint8_t request = sf::make_flags(false);
  const uint8_t reply = sf::make_flags(true);
  CHECK_FALSE(sf::flags_is_reply(request));
  CHECK(sf::flags_is_reply(reply));
  CHECK(sf::flags_version(request) == sf::kVersion);
  CHECK(sf::flags_version(reply) == sf::kVersion);
}

TEST_CASE("a frame is magic, flags, module, type, u32 length, payload, CRC-32") {
  // A reply frame: module 4, type 7, payload {0xAA, 0xBB}.
  const uint8_t payload[] = {0xAA, 0xBB};
  const auto frame = sf::build_frame(/*reply=*/true, /*module=*/4, /*type=*/7, payload);
  REQUIRE(frame.size() == sf::kHeaderSize + sizeof(payload) + sf::kCrcSize);
  CHECK(frame[0] == 0x54); // magic, little-endian ("OT")
  CHECK(frame[1] == 0x4F);
  CHECK(frame[2] == sf::make_flags(true)); // version << 4 | reply
  CHECK(frame[3] == 4);                    // module
  CHECK(frame[4] == 7);                    // type
  CHECK(frame[5] == 0x02);                 // payload length, u32 little-endian
  CHECK(frame[6] == 0);
  CHECK(frame[7] == 0);
  CHECK(frame[8] == 0);
  CHECK(frame[9] == 0xAA); // payload
  CHECK(frame[10] == 0xBB);
  // the CRC covers the header and the payload
  const uint32_t crc = sf::crc32(std::span<const uint8_t>(frame.data(), sf::kHeaderSize + 2));
  CHECK(sf::get_u32(std::span<const uint8_t>(frame).subspan(sf::kHeaderSize + 2)) == crc);
}

TEST_CASE("the parser returns back-to-back frames in order") {
  sf::StreamParser parser;
  std::vector<uint8_t> stream;
  auto append = [&](const std::vector<uint8_t> &f) {
    stream.insert(stream.end(), f.begin(), f.end());
  };
  const uint8_t data[] = {1, 2, 3, 4, 5};
  append(sf::build_frame(false, 0, 0x02, data)); // module 0, request
  append(sf::build_frame(true, 4, 0xC2));        // module 4, reply, empty payload
  append(sf::build_frame(false, 5, 0x50, data)); // module 5, request

  const auto frames = parser.feed(stream);
  REQUIRE(frames.size() == 3);
  CHECK(parser.buffered() == 0);
  CHECK(parser.dropped_bytes() == 0);

  CHECK(frames[0].module == 0);
  CHECK(frames[0].type == 0x02);
  CHECK_FALSE(frames[0].is_reply());
  CHECK(frames[0].version() == sf::kVersion);
  REQUIRE(frames[0].payload.size() == sizeof(data));
  CHECK(std::memcmp(frames[0].payload.data(), data, sizeof(data)) == 0);

  CHECK(frames[1].module == 4);
  CHECK(frames[1].type == 0xC2);
  CHECK(frames[1].is_reply());
  CHECK(frames[1].payload.empty());

  CHECK(frames[2].module == 5);
  CHECK(frames[2].type == 0x50);
  CHECK_FALSE(frames[2].is_reply());
}

TEST_CASE("the parser reassembles frames that arrive a byte at a time") {
  const uint8_t data[] = {9, 8, 7};
  auto stream = sf::build_frame(false, 2, 0x10, data);
  const auto ok = sf::build_frame(true, 2, 0x11);
  stream.insert(stream.end(), ok.begin(), ok.end());

  sf::StreamParser parser;
  const auto frames = feed_bytewise(parser, stream);
  REQUIRE(frames.size() == 2);
  CHECK(parser.dropped_bytes() == 0);
  CHECK(frames[0].type == 0x10);
  CHECK(frames[0].payload.size() == sizeof(data));
  CHECK(frames[1].type == 0x11);
  CHECK(frames[1].is_reply());
}

TEST_CASE("the parser drops garbage and a corrupted frame, then resyncs") {
  const uint8_t payload[] = {0xDE, 0xAD, 0xBE, 0xEF};
  std::vector<uint8_t> stream = {0x00, 0xFF, 0x42, 0x54 /* a lone 'T' of the magic */};
  auto corrupted = sf::build_frame(false, 1, 0x02, payload);
  corrupted[sf::kHeaderSize] ^= 0xFF; // flip a payload byte: CRC mismatch
  stream.insert(stream.end(), corrupted.begin(), corrupted.end());
  const auto good = sf::build_frame(true, 1, 0x05);
  stream.insert(stream.end(), good.begin(), good.end());

  sf::StreamParser parser;
  const auto frames = parser.feed(stream);
  REQUIRE(frames.size() == 1);
  CHECK(frames[0].type == 0x05);
  CHECK(frames[0].is_reply());
  CHECK(parser.dropped_bytes() > 0);
  CHECK(parser.buffered() == 0);
}

TEST_CASE("payloads are limited to kMaxPayloadSize") {
  SUBCASE("a header announcing a larger payload is dropped, and the parser recovers") {
    std::vector<uint8_t> bogus;
    sf::put_u16(bogus, sf::kMagic);
    bogus.push_back(sf::make_flags(false)); // flags
    bogus.push_back(0);                     // module
    bogus.push_back(0);                     // type
    sf::put_u32(bogus, static_cast<uint32_t>(sf::kMaxPayloadSize + 1));
    sf::put_u32(bogus, sf::crc32(std::span<const uint8_t>(bogus.data(), bogus.size())));
    std::vector<uint8_t> stream = bogus;
    const auto good = sf::build_frame(false, 0, 0x03);
    stream.insert(stream.end(), good.begin(), good.end());

    sf::StreamParser parser;
    const auto frames = parser.feed(stream);
    REQUIRE(frames.size() == 1);
    CHECK(frames[0].type == 0x03);
    CHECK(parser.dropped_bytes() > 0);
    CHECK(parser.buffered() < sf::kMaxFrameSize);
  }
  SUBCASE("build_frame refuses a larger payload") {
    const std::vector<uint8_t> too_big(sf::kMaxPayloadSize + 1, 0xAB);
    CHECK(sf::build_frame(false, 0, 0x02, too_big).empty());
  }
  SUBCASE("a maximum-size frame round-trips") {
    const std::vector<uint8_t> max_size(sf::kMaxPayloadSize, 0xCD);
    const auto max_frame = sf::build_frame(false, 0, 0x02, max_size);
    CHECK(max_frame.size() == sf::kHeaderSize + sf::kMaxPayloadSize + sf::kCrcSize);
    CHECK(max_frame.size() <= sf::kMaxFrameSize);
    sf::StreamParser parser;
    const auto frames = parser.feed(max_frame);
    REQUIRE(frames.size() == 1);
    CHECK(frames[0].payload == max_size);
  }
}

TEST_CASE("an optional u16 correlation id follows the type") {
  const uint8_t p[] = {1, 2, 3};

  SUBCASE("without one, the frame is byte-identical to a plain frame") {
    const auto plain = sf::build_frame(false, 4, 0x10, p);
    CHECK(plain == sf::build_frame(false, 4, 0x10, p, std::nullopt));
    CHECK(plain.size() == sf::kHeaderSize + sizeof(p) + sf::kCrcSize);
  }
  SUBCASE("with one, the header grows and the flag is set") {
    const auto withc = sf::build_frame(true, 4, 0xC0, p, uint16_t{0xBEEF});
    REQUIRE(withc.size() == sf::kHeaderSize + sf::kCorrelationSize + sizeof(p) + sf::kCrcSize);
    CHECK(withc[2] == (sf::make_flags(true) | sf::kFlagCorrelation));
    CHECK(withc[5] == 0xEF); // correlation id, u16 little-endian, after the type
    CHECK(withc[6] == 0xBE);
  }
  SUBCASE("plain and correlated frames parse in one stream") {
    std::vector<uint8_t> stream = sf::build_frame(false, 4, 0x10, p);
    const auto withc = sf::build_frame(true, 4, 0xC0, p, uint16_t{0xBEEF});
    stream.insert(stream.end(), withc.begin(), withc.end());

    sf::StreamParser parser;
    const auto frames = feed_bytewise(parser, stream);
    REQUIRE(frames.size() == 2);
    CHECK(parser.dropped_bytes() == 0);
    CHECK_FALSE(frames[0].has_correlation());
    CHECK_FALSE(frames[0].correlation.has_value());
    CHECK(frames[1].has_correlation());
    CHECK(frames[1].correlation.value_or(0) == 0xBEEF);
    CHECK(frames[1].module == 4);
    CHECK(frames[1].type == 0xC0);
    CHECK(frames[1].is_reply());
    CHECK(frames[1].payload.size() == sizeof(p));
  }
}
