// Fonts whose letters are not all as wide: drawn with a Renderer and with a Raster, and compared
// with what the font says, worked out pixel by pixel.
#include <array>
#include <set>
#include <string>

#include "render2d_fixture.hpp"
#include "render2d_fonts.hpp"
#include "render2d_raster.hpp"

using namespace render2d_test;
using render2d::Font;
using render2d::Glyph;

namespace {
/// A font of random letters, and what it looks at.
struct OwnFont {
  std::vector<uint8_t> lines{};
  std::vector<Glyph> glyphs{};
  std::vector<char16_t> more{};
  Font font{};

  /// @param bits For each pixel, or 0 for one whose letters are all as wide.
  OwnFont(Random &random, int bits) {
    if (bits == 0) {
      const int height = 1 + random.up_to(9);
      for (int i = height * (1 + random.up_to(5)) + random.up_to(height - 1); i > 0; i--)
        lines.push_back(random.one_in(4) ? 0 : static_cast<uint8_t>(random.up_to(255)));
      font = {.lines = lines, .width = 1 + random.up_to(10), .height = height, .first = 'a'};
      return;
    }
    const std::array<char16_t, 6> others{0x7f, 0xb0, 0xe4, 0x3a9, 0x20ac, 0xfffd};
    const int in_a_row = random.up_to(5);
    for (const char16_t code : others)
      if (in_a_row == 0 || !random.one_in(3))
        more.push_back(code);
    lines.resize(static_cast<size_t>(random.up_to(3)));
    for (size_t i = 0; i < static_cast<size_t>(in_a_row) + more.size(); i++) {
      const int width = random.up_to(3) * random.up_to(6), height = random.up_to(9),
                stride = (width * bits + 7) / 8;
      glyphs.push_back({.start = static_cast<uint32_t>(lines.size()),
                        .advance = static_cast<uint8_t>(random.up_to(12)),
                        .left = static_cast<int8_t>(random.up_to(8) - 4),
                        .top = static_cast<int8_t>(random.up_to(10) - 3),
                        .width = static_cast<uint8_t>(width),
                        .height = static_cast<uint8_t>(height)});
      for (int byte = 0; byte < stride * height; byte++) // (with some beside the letter)
        lines.push_back(random.one_in(4) ? 0 : static_cast<uint8_t>(random.up_to(255)));
    }
    font = {.lines = lines,
            .height = 1 + random.up_to(11),
            .first = 'a',
            .bits = bits,
            .glyphs = glyphs,
            .more = more};
  }
};

/// In UTF-8.
std::string utf8(char32_t code) {
  const auto byte = [](char32_t value) { return static_cast<char>(static_cast<uint8_t>(value)); };
  if (code < 0x80)
    return {byte(code)};
  if (code < 0x800)
    return {byte(0xc0 | code >> 6), byte(0x80 | (code & 0x3f))};
  if (code < 0x10000)
    return {byte(0xe0 | code >> 12), byte(0x80 | (code >> 6 & 0x3f)), byte(0x80 | (code & 0x3f))};
  return {byte(0xf0 | code >> 18), byte(0x80 | (code >> 12 & 0x3f)),
          byte(0x80 | (code >> 6 & 0x3f)), byte(0x80 | (code & 0x3f))};
}

/// Which of the glyphs a letter is, or of the letters without them.
size_t number_of(const Font &font, char32_t code) {
  const size_t count = font.glyphs.empty() ? font.lines.size() / static_cast<size_t>(font.height)
                                           : font.glyphs.size(),
               in_a_row = count - font.more.size();
  for (size_t i = 0; i < count; i++)
    if (code == (i < in_a_row ? static_cast<char32_t>(font.first) + i : font.more[i - in_a_row]))
      return i;
  return 0;
}
/// The same as a glyph.
Glyph glyph_of(const Font &font, char32_t code) {
  const size_t number = number_of(font, code);
  if (!font.glyphs.empty())
    return font.glyphs[number];
  return {.start = static_cast<uint32_t>(number * static_cast<size_t>(font.height)),
          .advance = static_cast<uint8_t>(font.width),
          .width = static_cast<uint8_t>(std::min(font.width, 8)),
          .height = static_cast<uint8_t>(font.height)};
}

/// How much of each pixel the letters cover, one after the other, in the simplest way.
void each_pixel(const Font &font, const std::u32string &text, int left, int top, int size,
                const std::function<void(int x, int y, double part)> &put) {
  int x = left, y = top;
  for (const char32_t code : text) {
    if (code == U'\n') {
      x = left;
      y += font.height * size;
      continue;
    }
    const Glyph glyph = glyph_of(font, code);
    const int stride = (glyph.width * font.bits + 7) / 8;
    for (int row = 0; row < glyph.height; row++)
      for (int column = 0; column < glyph.width; column++) {
        int part = 0;
        for (int bit = column * font.bits; bit < (column + 1) * font.bits; bit++)
          part =
              2 * part + (font.lines[glyph.start + static_cast<size_t>(row * stride + bit / 8)] >>
                              (7 - bit % 8) &
                          1);
        if (part == 0 || glyph.top + row < 0 || glyph.top + row >= font.height)
          continue; // (what is above or below its line of text is not seen)
        for (int i = 0; i < size * size; i++)
          put(x + (glyph.left + column) * size + i % size, y + (glyph.top + row) * size + i / size,
              part / static_cast<double>((1 << font.bits) - 1));
      }
    x += glyph.advance * size;
  }
}
/// The room of a text: its longest line, and all of them.
std::pair<int, int> room_of(const Font &font, const std::u32string &text) {
  int longest = 0, now = 0, lines = 1;
  for (const char32_t code : text) {
    if (code == U'\n') {
      now = 0;
      lines++;
      continue;
    }
    longest = std::max(longest, now += glyph_of(font, code).advance);
  }
  return {longest, lines * font.height};
}

std::array<double, 3> channels(uint16_t color) {
  return {static_cast<double>(color >> 11), static_cast<double>(color >> 5 & 63),
          static_cast<double>(color & 31)};
}
const std::array<std::pair<const char *, const Font *>, 4> kFonts{
    {{"kFont16", &render2d::kFont16},
     {"kFont24", &render2d::kFont24},
     {"kFont32", &render2d::kFont32},
     {"kDigits48", &render2d::kDigits48}}};
} // namespace

TEST_CASE("letters of any size are drawn as the font says") {
  size_t seen = 0, half = 0;
  for (uint32_t seed = 0; seed < 300U * kTimes; seed++) {
    CAPTURE(seed);
    Random random(seed);
    const int bits = random.one_in(3) ? 0 : 1 << random.up_to(2);
    const OwnFont own(random, bits);
    const Font &font = own.font;
    REQUIRE(font.is_valid());
    std::u32string text;
    std::string bytes;
    for (int i = random.up_to(9); i >= 0; i--) {
      const std::array<char32_t, 14> some{U'a', U'b', U'c', U'd',  U'e',   U'f',    U'z',
                                          0x7f, 0xb0, 0xe4, 0x3a9, 0x20ac, 0x1f600, U'\n'};
      text += some[static_cast<size_t>(random.up_to(13))];
      if (bits == 0 && text.back() > 0xff) // it has a letter for each byte
        text.back() = U'b';
      bytes += bits == 0 ? std::string(1, static_cast<char>(text.back())) : utf8(text.back());
    }
    const int size = 1 + (random.one_in(2) ? random.up_to(3) : 0), x = random.up_to(70) - 25,
              y = random.up_to(50) - 20;
    const auto [width, height] = room_of(font, text);
    CHECK(font.size_of(bytes, size) ==
          Vector(static_cast<float>(width * size), static_cast<float>(height * size)));

    // with a Renderer, over a color and in strips
    const uint16_t under = static_cast<uint16_t>(random.up_to(0xffff)),
                   color = static_cast<uint16_t>(random.up_to(0xffff));
    const float opacity = random.one_in(2) ? 1.0f : random.from(0.1f, 1);
    Renderer renderer(
        {.width = 50, .height = 40, .strip_height = 1 + random.up_to(39), .background = under});
    renderer.begin();
    renderer.draw_text(bytes, Vector(static_cast<float>(x), static_cast<float>(y)),
                       {.color = color, .opacity = opacity}, size, font);
    const Picture picture = picture_of(renderer);
    std::vector<std::array<double, 3>> expected(50 * 40, channels(under));
    std::vector<uint16_t> solid(50 * 40, under);
    std::vector<int> layers(50 * 40, 0);
    const auto over = channels(color);
    each_pixel(font, text, x, y, size, [&](int px, int py, double part) {
      // what is beside the room of the text is not seen
      if (px < std::max(x, 0) || px >= std::min(x + width * size, 50) || py < 0 || py >= 40)
        return;
      const auto at = static_cast<size_t>(py * 50 + px);
      for (size_t i = 0; i < 3; i++)
        expected[at][i] += (over[i] - expected[at][i]) * part * static_cast<double>(opacity);
      layers[at]++;
      if (part == 1)
        solid[at] = color;
      seen++;
      half += part < 1 ? 1 : 0;
    });
    int wrong = 0;
    for (size_t at = 0; at < expected.size(); at++) {
      const auto found = channels(picture.pixels[at]);
      const double most[] = {1.6, 2.1, 1.6}; // (32 steps of opacity, and whole numbers)
      for (size_t i = 0; i < 3; i++)
        wrong += std::abs(found[i] - expected[at][i]) > most[i] * layers[at] ? 1 : 0;
      if (opacity == 1 && layers[at] == 1 && solid[at] == color)
        wrong += picture.pixels[at] == color ? 0 : 1;
    }
    CHECK(wrong == 0);

    // and with a Raster, which draws what is covered by a half or more
    std::vector<uint16_t> direct(50 * 40, 0), wanted(50 * 40, 0);
    const int lines = 1 + random.up_to(39), before = random.up_to(9);
    for (int first = 0; first < 40; first += lines) {
      const int count = std::min(lines, 40 - first);
      const render2d::Raster raster(render2d::Rect{0, first, 50, count},
                                    [&](int px, int py, int run, uint16_t value) {
                                      REQUIRE(px >= 0);
                                      REQUIRE(px + run <= 50);
                                      REQUIRE(run > 0);
                                      REQUIRE(py >= first);
                                      REQUIRE(py < first + count);
                                      std::fill_n(direct.begin() + py * 50 + px, run, value);
                                    });
      CHECK(raster.text(x + before, y, bytes, 7, size, font, before));
    }
    each_pixel(font, text, x, y, size, [&](int px, int py, double part) {
      if (part >= 0.5 && px >= 0 && px < 50 && py >= 0 && py < 40)
        wanted[static_cast<size_t>(py * 50 + px)] = 7;
    });
    CHECK(direct == wanted);
  }
  CHECK(seen > 5000U * kTimes);
  CHECK(half > 2000U * kTimes);
}

TEST_CASE("a text is UTF-8, and other bytes are a letter each") {
  const auto letters = [](std::string_view text, const Font &font) {
    std::u32string found;
    while (!text.empty())
      found += font.take(text);
    return found;
  };
  const Font &font = render2d::kFont16;
  CHECK(letters("a\xc2\xb0\xe2\x82\xac\xf0\x9f\x98\x80z", font) == U"a°€\U0001f600z");
  CHECK(letters("20 \xb0"
                "C",
                font) == U"20 °C"); // as Latin-1 has it
  // what ends too early, or goes on with something else
  CHECK(letters("\xe2\x82", font) == std::u32string{0xe2, 0x82});
  CHECK(letters("\xc3", font) == std::u32string{0xc3});
  CHECK(letters("\xf0\x9f\x98"
                "a",
                font) == std::u32string{0xf0, 0x9f, 0x98, U'a'});
  CHECK(letters("\xc3\xc3\xa4", font) == std::u32string{0xc3, 0xe4});
  CHECK(letters("\xff\xc0\xc1\xf5\x80\x80\x80", font) ==
        std::u32string{0xff, 0xc0, 0xc1, 0xf5, 0x80, 0x80, 0x80});
  CHECK(letters(std::string_view("\xe2\x82\xac").substr(0, 2), font) == std::u32string{0xe2, 0x82});
  // longer than it has to be
  CHECK(letters("\xe0\x80\x8a\xf0\x80\x80\x8a", font) ==
        std::u32string{0xe0, 0x80, 0x8a, 0xf0, 0x80, 0x80, 0x8a});
  CHECK(letters("\xe0\xa0\x80\xf0\x90\x80\x80", font) == U"\u0800\U00010000");
  // the small font has a letter for each byte
  CHECK(letters("\xc3\xa4", render2d::kSmallFont) == std::u32string{0xc3, 0xa4});
  CHECK(render2d::kSmallFont.size_of("\xc3\xa4") == Vector(12, 8));
  CHECK(font.size_of("\xc3\xa4") == font.size_of(" ")); // (which it has not)
  CHECK(font.size_of("\xc2\xb0").x() > 0);
  CHECK(font.size_of("") == Vector(0, 16));
  CHECK(font.size_of("a\n") == Vector(font.size_of("a").x(), 32));
}

TEST_CASE("a letter that is not in the font is its first one") {
  Random random(1);
  OwnFont own(random, 2);
  for (const char32_t code : {0U, 0x60U, 0x66U, 0x80U, 0x3a8U, 0x100b0U, 0x10ffffU, 0xffffffffU}) {
    const Font::Letter letter = own.font.letter(code);
    CHECK(letter.lines == own.lines.data() + own.glyphs[0].start);
    CHECK(letter.width == own.glyphs[0].width);
    CHECK(letter.advance == own.glyphs[0].advance);
  }
  // (0x100b0 is not 0xb0)
  CHECK(render2d::kFont16.letter(0x100b0).height == 0);
  CHECK(render2d::kFont16.letter(0xb0).height > 0);
}

TEST_CASE("fonts that make no sense") {
  Random random(2);
  const OwnFont own(random, 4);
  const auto with = [&](const auto &change) {
    Font font = own.font;
    change(font);
    return font;
  };
  CHECK(own.font.is_valid());
  CHECK_FALSE(with([](Font &font) { font.height = 0; }).is_valid());
  CHECK_FALSE(with([](Font &font) { font.height = 256; }).is_valid());
  for (const int bits : {-1, 0, 3, 5, 8, 16})
    CHECK_FALSE(with([&](Font &font) { font.bits = bits; }).is_valid());
  const std::vector<char16_t> many(own.glyphs.size() + 1, u'a');
  CHECK_FALSE(with([&](Font &font) { font.more = many; }).is_valid());
  CHECK(with([&](Font &font) { font.more = std::span(many).first(own.glyphs.size()); }).is_valid());
  // letters without glyphs have a bit for each pixel
  Font small = render2d::kSmallFont;
  small.bits = 2;
  CHECK_FALSE(small.is_valid());
  // a letter whose pixels are not there is not seen, but it takes its room
  const std::vector<uint8_t> lines(8, 0xff);
  for (const uint32_t start : {0U, 1U, 8U, 9U, 0xffffffffU}) {
    CAPTURE(start);
    const std::array<Glyph, 1> glyphs{
        {{.start = start, .advance = 9, .left = 0, .top = 0, .width = 8, .height = 8}}};
    const Font font{.lines = lines, .height = 8, .glyphs = glyphs};
    REQUIRE(font.is_valid());
    CHECK(font.size_of("aa") == Vector(18, 8));
    Renderer renderer({.width = 20, .height = 10, .strip_height = 10});
    renderer.begin();
    CHECK(renderer.draw_text("a", Vector(1, 1), {.color = 1}, 1, font));
    const Picture picture = picture_of(renderer);
    CHECK(std::count(picture.pixels.begin(), picture.pixels.end(), 1) == (start == 0 ? 64 : 0));
  }
}

TEST_CASE("the fonts that are built in") {
  for (const auto &[name, font] : kFonts) {
    CAPTURE(name);
    REQUIRE(font->is_valid());
    CHECK(font->first == ' ');
    CHECK(font->letter(' ').height == 0);
    CHECK(font->letter(U'一').height == 0); // it leaves room for one that it has not
    std::set<std::vector<int>> all;
    const size_t in_a_row = font->glyphs.size() - font->more.size();
    CHECK(std::is_sorted(font->more.begin(), font->more.end()));
    size_t next = 0;
    for (size_t i = 0; i < font->glyphs.size(); i++) {
      const auto code = static_cast<char32_t>(i < in_a_row ? ' ' + i : font->more[i - in_a_row]);
      CAPTURE(static_cast<uint32_t>(code));
      const Font::Letter letter = font->letter(code);
      CHECK(font->glyphs[i].start == next); // one after the other, and none is left over
      next += static_cast<size_t>(letter.stride * letter.height);
      CHECK(letter.top >= 0);
      CHECK(letter.top + letter.height <= font->height);
      CHECK((i == 0 || letter.left >= 1)); // letters do not touch each other
      CHECK(letter.left + letter.width <= letter.advance - (i == 0 ? 0 : 1));
      std::vector<int> pixels{letter.top};
      for (int row = 0; row < letter.height; row++)
        for (int column = 0; column < letter.width; column++)
          pixels.push_back(letter.at(column, row));
      CHECK((i == 0 || *std::max_element(pixels.begin() + 1, pixels.end()) == 3));
      CHECK(all.insert(pixels).second); // no two are alike
    }
    CHECK(next == font->lines.size());
    for (char digit = '1'; digit <= '9'; digit++)
      CHECK(font->size_of(std::string(1, digit)) == font->size_of("0"));
  }
  for (const char *text : {"\xc2\xb0", "\xc2\xb5", "\xce\xa9", "\xe2\x86\x90", "~", "g"}) {
    CAPTURE(text);
    std::string_view rest = text;
    CHECK(render2d::kFont24.letter(render2d::kFont24.take(rest)).height > 0);
  }
  CHECK(render2d::kDigits48.size_of(" 7") == render2d::kDigits48.size_of("17"));
}

TEST_CASE("a raster that nothing is seen of is not drawn on") {
  int calls = 0;
  for (const render2d::Font *font : {&render2d::kSmallFont, &render2d::kFont16})
    for (const int width : {-60, -1, 0, 1})
      for (const int height : {-1, 0, 9})
        for (const int scale : {1, 2, 3})
          for (int x = -80; x < 5; x++) {
            const render2d::Raster raster(render2d::Rect{-20, 0, width, height},
                                          [&](int px, int, int run, uint16_t) {
                                            calls++;
                                            CHECK(px == -20);
                                            CHECK(run == 1);
                                            CHECK(width == 1);
                                            CHECK(height == 9);
                                          });
            CHECK(raster.text(x, 0, "Temperature", 1, scale, *font));
          }
  CHECK(calls > 100);
}

TEST_CASE("a letter that begins far down") {
  const std::vector<uint8_t> lines{0xf0};
  const std::array<Glyph, 1> glyphs{{{.advance = 5, .top = 199, .width = 4, .height = 1}}};
  const Font font{.lines = lines, .height = 200, .glyphs = glyphs};
  Renderer renderer({.width = 10, .height = 210, .strip_height = 30});
  renderer.begin();
  CHECK(renderer.draw_text("a", Vector(2, 5), {.color = 1}, 1, font));
  const Picture picture = picture_of(renderer);
  CHECK(std::count(picture.pixels.begin(), picture.pixels.end(), 1) == 4);
  CHECK(picture.at(2, 204) == 1);
}
