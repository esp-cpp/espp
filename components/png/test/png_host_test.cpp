// Host tests of the PNG decoder. The pictures in golden/ are written by python's zlib (see
// make_golden.py there). What is in them follows from the place, so it is worked out here again.

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <random>
#include <string>
#include <vector>

#include <doctest/doctest.h>

#include "png.hpp"

using espp::png::decode;
using espp::png::decode_indices;
using espp::png::info;
using espp::png::Palette;
using espp::png::palette;
using espp::png::Result;

namespace {
constexpr int kWidth = 37, kHeight = 23;

std::vector<uint8_t> read(const std::string &name) {
  std::ifstream file("golden/" + name + ".png", std::ios::binary);
  REQUIRE_MESSAGE(file.good(), name);
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

/// The value of a channel: as sample() in make_golden.py.
uint32_t sample(int x, int y, int channel, int bits) {
  const auto value =
      static_cast<uint32_t>((x / 8 + y / 8) % 2 != 0 ? 37 * x + 91 * y * (channel + 1)
                                                     : x * x * 257 + y * 13 * (channel + 3));
  return y % 5 == 4 ? value * 2654435761U >> (32 - bits) : value % (1U << bits);
}
std::array<uint8_t, 4> expected(int x, int y, int kind, int bits, bool clear) {
  const auto value = [&](int channel) { return sample(x, y, channel, bits); };
  const auto byte = [&](int channel) {
    return static_cast<uint8_t>(bits == 16 ? value(channel) >> 8
                                           : value(channel) * (255U / ((1U << bits) - 1)));
  };
  const auto same = [&](int at_x, int at_y, int channel) {
    return value(channel) == sample(at_x, at_y, channel, bits);
  };
  switch (kind) {
  case 0: {
    const bool is_clear = clear && (bits == 16 ? same(3, 2, 0) : value(0) == 5);
    return {byte(0), byte(0), byte(0), is_clear ? uint8_t(0) : uint8_t(255)};
  }
  case 2: {
    const bool is_clear = clear && same(9, 3, 0) && same(9, 3, 1) && same(9, 3, 2);
    return {byte(0), byte(1), byte(2), is_clear ? uint8_t(0) : uint8_t(255)};
  }
  case 3: {
    const uint32_t i = value(0);
    return {static_cast<uint8_t>(i * 7), static_cast<uint8_t>(255 - i), static_cast<uint8_t>(i * i),
            clear && i < 10 ? static_cast<uint8_t>(17 * i) : uint8_t(255)};
  }
  case 4:
    return {byte(0), byte(0), byte(0), byte(1)};
  default:
    return {byte(0), byte(1), byte(2), byte(3)};
  }
}
/// How many pixels are not as they should be. All of the rows have to come, in order.
int wrong(const std::vector<uint8_t> &file, int kind, int bits, bool clear) {
  int count = 0, rows = 0;
  const auto result = decode(file, [&](int y, std::span<const uint8_t> pixels) {
    CHECK(y == rows);
    rows++;
    REQUIRE(pixels.size() == 4 * kWidth);
    for (int x = 0; x < kWidth; x++) {
      const auto want = expected(x, y, kind, bits, clear);
      count += !std::equal(want.begin(), want.end(), pixels.begin() + 4 * x);
    }
    return true;
  });
  CHECK(result == Result::Good);
  CHECK(rows == kHeight);
  return count;
}
/// How it goes, whatever comes out.
Result only(const std::vector<uint8_t> &file) {
  return decode(file, [](int, std::span<const uint8_t>) { return true; });
}
/// The bytes of a file without those of its pixels: with others in their place. Their checksums are
/// not looked at.
std::vector<uint8_t> with_pixels(const std::vector<uint8_t> &file,
                                 const std::vector<uint8_t> &data) {
  constexpr std::array<uint8_t, 4> kName{'I', 'D', 'A', 'T'};
  const auto at = std::search(file.begin(), file.end(), kName.begin(), kName.end());
  std::vector<uint8_t> changed(file.begin(), at - 4);
  for (const int shift : {24, 16, 8, 0})
    changed.push_back(static_cast<uint8_t>(data.size() >> shift));
  changed.insert(changed.end(), kName.begin(), kName.end());
  changed.insert(changed.end(), data.begin(), data.end());
  changed.insert(changed.end(), 4, uint8_t(0));
  return changed;
}
/// Give the piece at a place in a file the checksum that it has to have.
void seal(std::vector<uint8_t> &file, size_t at) {
  const size_t end = at + 8 + (static_cast<size_t>(file[at + 2]) << 8 | file[at + 3]);
  uint32_t sum = ~0U;
  for (size_t i = at + 4; i < end; i++) {
    sum ^= file[i];
    for (int bit = 0; bit < 8; bit++)
      sum = sum >> 1 ^ (sum & 1 ? 0xedb88320U : 0U);
  }
  for (size_t i = 0; i < 4; i++)
    file[end + i] = static_cast<uint8_t>(~sum >> (24 - 8 * i));
}
} // namespace

TEST_CASE("pixels of every kind") {
  const std::array<std::pair<int, std::vector<int>>, 5> kinds{
      {{0, {1, 2, 4, 8, 16}}, {2, {8, 16}}, {3, {1, 2, 4, 8}}, {4, {8, 16}}, {6, {8, 16}}}};
  for (const auto &[kind, all_bits] : kinds) {
    for (const int bits : all_bits) {
      CAPTURE(kind);
      CAPTURE(bits);
      const auto file = read(std::to_string(kind) + "_" + std::to_string(bits));
      CHECK(wrong(file, kind, bits, false) == 0);
      const auto found = info(file);
      REQUIRE(found.has_value());
      CHECK(found->width == kWidth);
      CHECK(found->height == kHeight);
      CHECK(found->transparent == (kind == 4 || kind == 6));
      CHECK(info(std::vector<uint8_t>(file.begin(), file.begin() + 33)).has_value());
    }
  }
}

TEST_CASE("colors that are transparent") {
  for (const auto &[kind, bits] :
       {std::pair{0, 4}, std::pair{0, 16}, std::pair{2, 8}, std::pair{2, 16}, std::pair{3, 4}}) {
    CAPTURE(kind);
    CAPTURE(bits);
    const auto file = read(std::to_string(kind) + "_" + std::to_string(bits) + "_clear");
    CHECK(wrong(file, kind, bits, true) == 0);
    CHECK(info(file)->transparent);
  }
}

TEST_CASE("packed in every way") {
  for (const char *how : {"stored", "fixed", "pieces"}) {
    CAPTURE(how);
    CHECK(wrong(read(std::string("6_8_") + how), 6, 8, false) == 0);
  }
}

TEST_CASE("the one who takes the rows can stop it") {
  int rows = 0;
  CHECK(decode(read("6_8"), [&](int y, std::span<const uint8_t>) {
          rows++;
          return y < 4;
        }) == Result::Stopped);
  CHECK(rows == 5);
  CHECK(decode(read("6_8"), nullptr) == Result::Stopped);
}

TEST_CASE("another color in the palette, or another size, does not go unnoticed") {
  for (const char *name : {"PLTE", "tRNS", "IHDR"}) {
    auto file = read("3_4_clear");
    const std::string text = name;
    const auto at = std::search(file.begin(), file.end(), text.begin(), text.end());
    REQUIRE(at != file.end());
    *(at + 7) ^= 1;
    CAPTURE(name);
    CHECK(only(file) == Result::Damaged);
  }
}

TEST_CASE("a color for a display") {
  constexpr std::array<uint8_t, 4> kPixel{0xff, 0x84, 0x0f, 0};
  static_assert(espp::png::to_rgb565(kPixel.data()) == (31 << 11 | 33 << 5 | 1));
}

namespace {
/// A file with the numbers of colors in it, not packed at all.
struct Small {
  int width{1}, height{1}, bits{8}, kind{3};
  std::vector<uint8_t> colors{};       ///< three bytes each
  std::vector<uint8_t> transparency{}; ///< of the first ones
  std::vector<uint8_t> numbers{};      ///< of each pixel

  std::vector<uint8_t> file() const {
    std::vector<uint8_t> all{0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n'};
    const auto add = [&](const char *name, const std::vector<uint8_t> &data) {
      const size_t at = all.size();
      number(all, static_cast<uint32_t>(data.size()));
      all.insert(all.end(), name, name + 4);
      all.insert(all.end(), data.begin(), data.end());
      number(all, 0);
      seal(all, at);
    };
    std::vector<uint8_t> header;
    number(header, static_cast<uint32_t>(width));
    number(header, static_cast<uint32_t>(height));
    header.insert(header.end(), {static_cast<uint8_t>(bits), static_cast<uint8_t>(kind), uint8_t(0),
                                 uint8_t(0), uint8_t(0)});
    add("IHDR", header);
    if (!colors.empty())
      add("PLTE", colors);
    if (!transparency.empty())
      add("tRNS", transparency);
    std::vector<uint8_t> rows; // each with a byte for its filter, which is none
    const size_t size = static_cast<size_t>((width * bits + 7) / 8);
    for (int y = 0; y < height; y++) {
      rows.push_back(0);
      const size_t begin = rows.size();
      rows.resize(begin + size, 0);
      for (int x = 0; x < width; x++)
        rows[begin + static_cast<size_t>(x * bits / 8)] |= static_cast<uint8_t>(
            numbers[static_cast<size_t>(y * width + x)] << (8 - bits - x * bits % 8));
      if (width * bits % 8 != 0) // what is beside the picture can be anything
        rows.back() |= static_cast<uint8_t>((1 << (8 - width * bits % 8)) - 1);
    }
    std::vector<uint8_t> packed{0x78, 0x01, 1};
    REQUIRE(rows.size() < 65536);
    for (const uint32_t v :
         {static_cast<uint32_t>(rows.size()), ~static_cast<uint32_t>(rows.size())})
      packed.insert(packed.end(), {static_cast<uint8_t>(v), static_cast<uint8_t>(v >> 8)});
    packed.insert(packed.end(), rows.begin(), rows.end());
    uint32_t a = 1, b = 0;
    for (const uint8_t byte : rows) {
      a = (a + byte) % 65521;
      b = (b + a) % 65521;
    }
    number(packed, b << 16 | a);
    add("IDAT", packed);
    add("IEND", {});
    return all;
  }

private:
  static void number(std::vector<uint8_t> &to, uint32_t v) {
    for (const int shift : {24, 16, 8, 0})
      to.push_back(static_cast<uint8_t>(v >> shift));
  }
};
/// The numbers of all pixels, a byte each.
std::vector<uint8_t> numbers_of(const std::vector<uint8_t> &file, int width, int bits) {
  std::vector<uint8_t> all;
  int rows = 0;
  const auto result = decode_indices(
      file,
      [&](int y, std::span<const uint8_t> row) {
        CHECK(y == rows++);
        REQUIRE(row.size() == static_cast<size_t>(bits == 8 ? width : (width + 1) / 2));
        for (int x = 0; x < width; x++) {
          const uint8_t byte = row[static_cast<size_t>(bits == 8 ? x : x / 2)];
          all.push_back(bits == 8 ? byte
                                  : static_cast<uint8_t>(x % 2 == 0 ? byte >> 4 : byte & 15));
        }
        if (bits == 4 && width % 2 != 0)
          CHECK((row.back() & 15) == 0);
        return true;
      },
      bits);
  CHECK(result == Result::Good);
  return all;
}
} // namespace

TEST_CASE("the numbers of the colors, and the palette") {
  std::mt19937 random(5);
  const auto up_to = [&](int most) {
    return static_cast<int>(random() % (static_cast<uint32_t>(most) + 1));
  };
  const auto byte = [&] { return static_cast<uint8_t>(random()); };
  for (int run = 0; run < 3000; run++) {
    CAPTURE(run);
    const int bits = 1 << up_to(3), most = 1 << bits;
    Small small{.width = 1 + up_to(40),
                .height = 1 + up_to(9),
                .bits = bits,
                .kind = up_to(3) == 0 ? 0 : 3};
    // (8 bits are often used for a few colors too)
    const int count =
        small.kind == 0 ? most : 1 + up_to((up_to(1) == 0 ? most : std::min(most, 16)) - 1);
    if (small.kind == 3) {
      small.colors.resize(static_cast<size_t>(3 * count));
      std::generate(small.colors.begin(), small.colors.end(), byte);
      small.transparency.resize(static_cast<size_t>(up_to(1) == 0 ? 0 : up_to(count)));
      std::generate(small.transparency.begin(), small.transparency.end(), byte);
    } else if (up_to(1) == 0) {
      small.transparency = {0, static_cast<uint8_t>(up_to(most - 1))}; // one gray
    }
    small.numbers.resize(static_cast<size_t>(small.width * small.height));
    std::generate(small.numbers.begin(), small.numbers.end(),
                  [&] { return static_cast<uint8_t>(up_to(count - 1)); });
    const auto file = small.file();
    CHECK(numbers_of(file, small.width, 8) == small.numbers);
    if (count <= 16)
      CHECK(numbers_of(file, small.width, 4) == small.numbers);
    else
      CHECK(decode_indices(
                file, [](int, std::span<const uint8_t>) { return true; }, 4) ==
            Result::Unsupported);
    // and they stand for the colors that decode() gives
    const auto colors = palette(file);
    REQUIRE(colors.has_value());
    CHECK(colors->count == static_cast<size_t>(count));
    size_t at = 0, wrong = 0;
    CHECK(decode(file, [&](int, std::span<const uint8_t> pixels) {
            for (size_t i = 0; i < pixels.size(); i += 4) {
              const uint8_t number = small.numbers[at++];
              wrong += colors->colors[number] != espp::png::to_rgb565(&pixels[i]) ||
                       colors->opacity[number] != pixels[i + 3];
            }
            return true;
          }) == Result::Good);
    CHECK(wrong == 0);
    size_t opacities = 0;
    for (size_t i = 0; i < 256; i++) {
      if (colors->opacity[i] < 255)
        opacities = i + 1;
      if (i >= static_cast<size_t>(count) && colors->colors[i] != 0)
        wrong++;
    }
    CHECK(wrong == 0);
    CHECK(colors->opacities == opacities);
  }
}

TEST_CASE("pictures whose pixels are no numbers of colors") {
  const auto any = [](int, std::span<const uint8_t>) { return true; };
  for (const char *name : {"0_16", "2_8", "2_16", "4_8", "4_16", "6_8", "6_16"}) {
    CAPTURE(name);
    CHECK(!palette(read(name)).has_value());
    CHECK(decode_indices(read(name), any) == Result::Unsupported);
  }
  for (const char *name : {"0_1", "0_2", "0_4", "0_8", "3_1", "3_2", "3_4", "3_8"}) {
    CAPTURE(name);
    CHECK(palette(read(name)).has_value());
    CHECK(decode_indices(read(name), any) == Result::Good);
    for (const int bits : {0, 1, 2, 3, 5, 7, 16, 32, -4})
      CHECK(decode_indices(read(name), any, bits) == Result::Unsupported);
    CHECK(decode_indices(read(name), nullptr) == Result::Stopped);
  }
  // one of a color that there is not is black, and where 4 bits cannot say it the file is damaged
  Small small{.width = 2, .colors = {9, 99, 199}, .numbers = {0, 15}};
  CHECK(numbers_of(small.file(), 2, 4) == small.numbers);
  CHECK(palette(small.file())->colors[15] == 0);
  small.numbers[1] = 16;
  CHECK(numbers_of(small.file(), 2, 8) == small.numbers);
  CHECK(decode_indices(small.file(), any, 4) == Result::Damaged);
  // of more colors than its bits can say the rest is of no use
  Small many{.width = 3, .bits = 4, .numbers = {0, 7, 15}};
  for (int i = 0; i < 3 * 20; i++)
    many.colors.push_back(static_cast<uint8_t>(4 * i));
  CHECK(palette(many.file())->count == 16);
  CHECK(palette(many.file())->colors[16] == 0);
  CHECK(numbers_of(many.file(), 3, 4) == many.numbers);
  // and it may say how opaque colors are that there are not
  Small odd{.width = 1, .colors = {1, 2, 3}, .transparency = {255, 128, 0, 7}, .numbers = {0}};
  CHECK(palette(odd.file())->count == 1);
  CHECK(palette(odd.file())->opacities == 4);
  CHECK(palette(odd.file())->opacity[2] == 0);
  CHECK(!palette({}).has_value());
  auto file = small.file();
  file.resize(33); // only its header
  CHECK(!palette(file).has_value());
}

TEST_CASE("what is no picture, or not one that it reads") {
  CHECK(only({}) == Result::NotPng);
  CHECK(!info({}).has_value());
  auto file = read("6_8");
  CHECK(only({file.begin(), file.begin() + 8}) == Result::Damaged);
  file[1] = 'J';
  CHECK(only(file) == Result::NotPng);
  CHECK(!info(file).has_value());
  const auto changed = [](size_t at, const std::vector<uint8_t> &to) {
    auto picture = read("6_8");
    std::copy(to.begin(), to.end(), picture.begin() + static_cast<std::ptrdiff_t>(at));
    seal(picture, 8); // (so that it is not the checksum that tells)
    return picture;
  };
  constexpr size_t kWidthAt = 16, kHeightAt = 20, kBitsAt = 24, kKindAt = 25, kLaceAt = 28;
  CHECK(only(changed(kWidthAt, {0, 0, 0, 0})) == Result::Damaged);
  CHECK(only(changed(kHeightAt, {0, 0, 0, 0})) == Result::Damaged);
  CHECK(only(changed(kBitsAt, {4})) == Result::Damaged); // color has 8 or 16
  CHECK(only(changed(kKindAt, {5})) == Result::Damaged);
  CHECK(only(changed(kKindAt, {3})) == Result::Damaged); // it has no palette
  CHECK(only(changed(kLaceAt, {2})) == Result::Damaged);
  CHECK(only(changed(kLaceAt, {1})) == Result::Unsupported);
  CHECK(only(changed(kWidthAt, {0, 0, 0x80, 0})) == Result::Unsupported);
  CHECK(only(changed(kWidthAt, {0xff, 0xff, 0xff, 0xff})) == Result::Unsupported);
  CHECK(info(changed(kLaceAt, {1})).has_value());
  // larger or smaller than what there is of it
  CHECK(only(changed(kHeightAt + 3, {kHeight + 1})) == Result::Damaged);
  CHECK(only(changed(kHeightAt + 3, {kHeight - 1})) == Result::Damaged);
  CHECK(only(changed(kHeightAt, {0, 0, 0x7f, 0xff})) == Result::Damaged);
}

namespace {
/// Makes blocks: those with the codes that every file can use, and those with their own.
class Blocks {
public:
  Blocks()
      : bytes_{0x78, 0x01} {}
  /// So many bytes that are 0.
  void fixed(int zeros) {
    put(0b010, 3);
    for (int i = 0; i < zeros; i++)
      put(0b00001100, 8);
    put(0, 7);
  }
  void own(int zeros) {
    put(0b100, 3);
    put(0, 5 + 5);
    put(14, 4);
    for (const int symbol : {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1})
      put(symbol == 18 || symbol == 1 ? 1 : 0, 3); // one bit each: 0 for 1, and 1 for 18
    put(0, 1);                                     // the byte 0 has a code of one bit,
    put(1 | (138 - 11) << 1, 8);                   // 255 others have none,
    put(1 | (117 - 11) << 1, 8);
    put(0, 2); // and the end has one, as has the only distance
    for (int i = 0; i < zeros; i++)
      put(0, 1);
    put(1, 1);
  }
  /// All of it, with the last block and the checksum of so many bytes that are 0.
  std::vector<uint8_t> done(uint32_t zeros) {
    put(0b011, 3);
    put(0, 7);
    put(0, (8 - count_) % 8);
    const uint32_t sum = zeros % 65521 << 16 | 1;
    for (const int shift : {24, 16, 8, 0})
      bytes_.push_back(static_cast<uint8_t>(sum >> shift));
    return bytes_;
  }

private:
  void put(int bits, int count) { // the lowest first
    now_ |= static_cast<uint32_t>(bits) << count_;
    for (count_ += count; count_ >= 8; count_ -= 8, now_ >>= 8)
      bytes_.push_back(static_cast<uint8_t>(now_));
  }
  std::vector<uint8_t> bytes_;
  uint32_t now_{0};
  int count_{0};
};
} // namespace

TEST_CASE("blocks with their own codes and without, one after the other") {
  const auto file = read("6_8");
  constexpr int kAll = (4 * kWidth + 1) * kHeight;
  Blocks blocks;
  blocks.fixed(100);
  blocks.fixed(1);
  blocks.own(200);
  blocks.fixed(7);
  blocks.own(0);
  blocks.own(20);
  blocks.fixed(kAll - 328);
  int rows = 0, others = 0;
  CHECK(decode(with_pixels(file, blocks.done(kAll)), [&](int, std::span<const uint8_t> pixels) {
          rows++;
          others += static_cast<int>(
              std::count_if(pixels.begin(), pixels.end(), [](uint8_t byte) { return byte != 0; }));
          return true;
        }) == Result::Good);
  CHECK(rows == kHeight);
  CHECK(others == 0);
}

TEST_CASE("very many blocks with nothing in them do not take long") {
  // as many with their own codes, which have to be made each time, take much longer
  const auto seconds_of = [&](bool own) {
    Blocks blocks;
    for (int i = 0; i < 50000; i++)
      own ? blocks.own(0) : blocks.fixed(0);
    blocks.fixed((4 * kWidth + 1) * kHeight);
    const auto file = with_pixels(read("6_8"), blocks.done((4 * kWidth + 1) * kHeight));
    double least = 1e9;
    for (int i = 0; i < 5; i++) {
      const auto begin = std::chrono::steady_clock::now();
      REQUIRE(only(file) == Result::Good);
      const std::chrono::duration<double> took = std::chrono::steady_clock::now() - begin;
      least = std::min(least, took.count());
    }
    return least;
  };
  CHECK(seconds_of(false) < 0.3 * seconds_of(true));
}

TEST_CASE("codes that make no sense") {
  const auto file = read("6_8");
  const auto with = [&](const std::vector<uint8_t> &data) { return only(with_pixels(file, data)); };
  CHECK(with({}) == Result::Damaged);
  CHECK(with({0x78}) == Result::Damaged);
  CHECK(with({0x78, 0x9d, 0, 0}) == Result::Damaged);          // its checksum
  CHECK(with({0x79, 0x9c, 3, 0}) == Result::Damaged);          // another method
  CHECK(with({0x78, 0xbb, 3, 0}) == Result::Damaged);          // with a dictionary
  CHECK(with({0x78, 0x9c, 7, 0}) == Result::Damaged);          // a block of the fourth kind
  CHECK(with({0x78, 0x9c, 1, 5, 0, 5, 0}) == Result::Damaged); // a length that is not its own check
  CHECK(with({0x78, 0x9c, 3, 0, 0, 0, 0, 1}) == Result::Damaged); // nothing in it
  // a copy from before the beginning: the fixed codes 257 and 0
  CHECK(with({0x78, 0x9c, 0x03, 0x02, 0, 0, 0, 1}) == Result::Damaged);
}

TEST_CASE("a set of codes has to be whole") {
  // the picture, all of it 0, with codes of its own: for 0, for the end, and one for a distance
  const auto with_codes = [](uint32_t bits_of_0, uint32_t bits_of_end, bool distance) {
    std::vector<uint8_t> data{0x78, 0x9c};
    size_t filled = 0;
    const auto put = [&](uint32_t value, int bits) {
      for (int i = 0; i < bits; i++, filled++) {
        if (filled % 8 == 0)
          data.push_back(0);
        data.back() |= static_cast<uint8_t>((value >> i & 1) << filled % 8);
      }
    };
    put(1, 1); // the last block
    put(2, 2); // with its own codes: 257 symbols, 1 distance, and the lengths of 18 of the codes
    put(0, 5); // that their lengths have: 1 bit for 18 (many zeros), and 2 for the lengths 1 and 2
    put(0, 5);
    put(14, 4);
    for (const uint32_t bits : {0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 0, 2})
      put(bits, 3);
    const auto length = [&](uint32_t bits) { put(bits == 1 ? 0b01 : 0b11, 2); };
    const auto zeros = [&](uint32_t times) {
      put(0, 1);
      put(times - 11, 7);
    };
    length(bits_of_0);
    zeros(138);
    zeros(117);
    length(bits_of_end);
    if (distance)
      length(1);
    else
      length(2);
    const size_t size = (kWidth * 4 + 1) * kHeight;
    // (the shorter code is the first, and of two as long the one of the lower symbol is)
    const bool zero_first = bits_of_0 <= bits_of_end;
    for (size_t i = 0; i < size; i++)
      put(zero_first ? 0 : 1, static_cast<int>(bits_of_0));
    put(zero_first ? 1 : 0, static_cast<int>(bits_of_end));
    for (const uint32_t byte :
         {static_cast<uint32_t>(size >> 8), static_cast<uint32_t>(size & 255), 0U, 1U})
      data.push_back(static_cast<uint8_t>(byte)); // the checksum of as many zeros
    return only(with_pixels(read("6_8"), data));
  };
  CHECK(with_codes(1, 1, true) == Result::Good);
  CHECK(with_codes(1, 2, true) == Result::Damaged); // there could be one more of 2 bits
  CHECK(with_codes(2, 1, true) == Result::Damaged);
  CHECK(with_codes(2, 2, true) == Result::Damaged);
  CHECK(with_codes(1, 1, false) == Result::Damaged); // a single one has 1 bit
}

TEST_CASE("damaged files do no harm") {
  // (the sanitizers look at this)
  std::mt19937 random(1);
  int good = 0, bad = 0;
  for (const char *name : {"0_1", "0_16_clear", "2_8_clear", "3_4_clear", "3_8", "4_16", "6_8",
                           "6_8_stored", "6_8_fixed", "6_8_pieces"}) {
    const auto file = read(name);
    for (int n = 0; n < 1500; n++) {
      auto damaged = file;
      if (n % 5 == 0) {
        damaged.resize(random() % file.size());
      } else {
        for (uint32_t times = 1 + random() % 3; times > 0; times--)
          damaged[random() % file.size()] = static_cast<uint8_t>(random());
      }
      const auto result = only(damaged);
      (result == Result::Good ? good : bad)++;
      info(damaged);
      palette(damaged);
      const int bits = n % 2 == 0 ? 8 : 4;
      const auto indices = decode_indices(
          damaged, [](int, std::span<const uint8_t>) { return true; }, bits);
      CHECK((indices == result || indices == Result::Unsupported || indices == Result::Damaged));
    }
    // any end is one too early, but for that of the last piece, which holds nothing, and the
    // checksum before it, which is not looked at
    for (size_t size = 0; size + 16 < file.size(); size += 7)
      CHECK(only({file.begin(), file.begin() + static_cast<std::ptrdiff_t>(size)}) != Result::Good);
  }
  CHECK(bad > 9000);
  CHECK(good > 0); // (a comment or a checksum may be anything)
}
