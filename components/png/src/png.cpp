#include "png.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstdlib>
#include <memory>
#include <new>

using namespace espp::png;

namespace {
using Bytes = std::span<const uint8_t>;

// Memory that says so when there is none. (Without exceptions, as programs for these chips mostly
// are, new ends the program then, also the one with std::nothrow.)
struct Free {
  void operator()(uint8_t *memory) const { std::free(memory); }
};
using Memory = std::unique_ptr<uint8_t[], Free>;
Memory allocate(size_t size) { return Memory(static_cast<uint8_t *>(std::calloc(size, 1))); }

#if defined(__GNUC__)
typedef uint32_t __attribute__((__may_alias__)) Pixel; // (clang takes it only like that)
#else
using Pixel = uint32_t;
#endif

uint32_t read_u32(const uint8_t *at) {
  return static_cast<uint32_t>(at[0]) << 24 | static_cast<uint32_t>(at[1]) << 16 |
         static_cast<uint32_t>(at[2]) << 8 | at[3];
}

constexpr uint32_t kind(const char (&name)[5]) {
  return static_cast<uint32_t>(name[0]) << 24 | static_cast<uint32_t>(name[1]) << 16 |
         static_cast<uint32_t>(name[2]) << 8 | static_cast<uint32_t>(name[3]);
}

/// The pieces that a file is made of, one after another.
class Chunks {
public:
  explicit Chunks(Bytes file)
      : left_(file) {}
  uint32_t kind() const { return kind_; }
  Bytes data() const { return data_; }
  /// Go to the next one. False at the end, or where the file is cut off.
  bool next() {
    if (left_.size() < 12)
      return false;
    const uint32_t size = read_u32(left_.data());
    if (size > left_.size() - 12)
      return false;
    kind_ = read_u32(left_.data() + 4);
    data_ = left_.subspan(8, size);
    sum_ = read_u32(left_.data() + 8 + size);
    left_ = left_.subspan(12 + static_cast<size_t>(size));
    return true;
  }
  /// Whether it is what it was. That takes a while, so it is only for the short ones: the pixels
  /// have a checksum of their own.
  bool is_whole() const {
    uint32_t sum = ~0U;
    const auto add = [&sum](uint32_t byte) {
      sum ^= byte;
      for (int bit = 0; bit < 8; bit++)
        sum = sum >> 1 ^ (sum & 1 ? 0xedb88320U : 0U);
    };
    for (const int shift : {24, 16, 8, 0})
      add(kind_ >> shift & 0xff);
    std::for_each(data_.begin(), data_.end(), add);
    return ~sum == sum_;
  }

private:
  Bytes left_;
  uint32_t kind_{0};
  Bytes data_{};
  uint32_t sum_{0};
};

/// What is said of the picture ahead of its pixels.
struct Header {
  enum Kind : uint8_t { Grey = 0, Color = 2, Palette = 3, GreyAlpha = 4, ColorAlpha = 6 };
  int width{0}, height{0};
  int bits{0}; ///< for each channel
  uint8_t kind{0};
  Bytes palette{};
  Bytes transparency{}; ///< that of the palette's colors, or the color that is transparent

  int channels() const {
    return kind == Color ? 3 : kind == GreyAlpha ? 2 : kind == ColorAlpha ? 4 : 1;
  }
  /// The bytes of a row, without the one for its filter.
  size_t row_size() const {
    return (static_cast<size_t>(width) * static_cast<size_t>(channels() * bits) + 7) / 8;
  }
  /// Whether each pixel is one number of up to 8 bits, and stands for a color.
  bool has_palette() const { return (kind == Grey || kind == Palette) && bits <= 8; }
  /// How many colors such a number can be of. (There may be fewer than its bits can say.)
  size_t colors() const {
    const size_t all = size_t(1) << bits;
    return kind == Palette ? std::min(palette.size() / 3, all) : all;
  }
  /// The color of such a number, in four bytes. (One that there is not is black, as elsewhere.)
  void color(size_t value, uint8_t *to) const {
    if (kind == Palette) {
      if (3 * value + 2 < palette.size())
        std::copy_n(palette.data() + 3 * value, 3, to);
      else
        std::fill_n(to, 3, uint8_t(0));
      to[3] = value < transparency.size() ? transparency[value] : uint8_t(255);
    } else {
      std::fill_n(to, 3, static_cast<uint8_t>(value * 255 / ((size_t(1) << bits) - 1)));
      const bool is_clear = !transparency.empty() &&
                            static_cast<size_t>(transparency[0] << 8 | transparency[1]) == value;
      to[3] = is_clear ? 0 : 255;
    }
  }
  /// How far back the same byte of the pixel before is.
  size_t pixel_size() const { return static_cast<size_t>(std::max(channels() * bits / 8, 1)); }
};

/// Read the header, and what follows until the first of the pixels.
Result read_header(Bytes file, Header &header, Chunks &chunks) {
  constexpr std::array<uint8_t, 8> kSignature{0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n'};
  if (file.size() < kSignature.size() ||
      !std::equal(kSignature.begin(), kSignature.end(), file.begin()))
    return Result::NotPng;
  chunks = Chunks(file.subspan(kSignature.size()));
  if (!chunks.next() || chunks.kind() != kind("IHDR") || chunks.data().size() != 13 ||
      !chunks.is_whole())
    return Result::Damaged;
  const uint8_t *at = chunks.data().data();
  const uint32_t width = read_u32(at), height = read_u32(at + 4);
  if (width == 0 || height == 0 || at[10] != 0 || at[11] != 0 || at[12] > 1)
    return Result::Damaged;
  header.width = static_cast<int>(std::min<uint32_t>(width, 32768));
  header.height = static_cast<int>(std::min<uint32_t>(height, 32768));
  header.bits = at[8];
  header.kind = at[9];
  const int bits = header.bits;
  const bool whole = bits == 8 || bits == 16, parts = bits == 1 || bits == 2 || bits == 4;
  switch (header.kind) {
  case Header::Grey:
    if (!whole && !parts)
      return Result::Damaged;
    break;
  case Header::Palette:
    if (bits != 8 && !parts)
      return Result::Damaged;
    break;
  case Header::Color:
  case Header::GreyAlpha:
  case Header::ColorAlpha:
    if (!whole)
      return Result::Damaged;
    break;
  default:
    return Result::Damaged;
  }
  if (width > 32767 || height > 32767 || at[12] == 1)
    return Result::Unsupported;
  return Result::Good;
}
Result read_colors(Header &header, Chunks &chunks) {
  while (chunks.next() && chunks.kind() != kind("IDAT")) {
    const bool colors = chunks.kind() == kind("PLTE");
    if (!colors && chunks.kind() != kind("tRNS"))
      continue;
    if (chunks.data().size() > 3 * 256 || !chunks.is_whole())
      return Result::Damaged;
    (colors ? header.palette : header.transparency) = chunks.data();
  }
  if (chunks.kind() != kind("IDAT"))
    return Result::Damaged;
  if (header.kind == Header::Palette && (header.palette.empty() || header.palette.size() % 3 != 0))
    return Result::Damaged;
  // (for the other two kinds it means nothing, and is of no use when it is too short)
  if (header.kind != Header::Palette &&
      header.transparency.size() < (header.kind == Header::Grey    ? 2U
                                    : header.kind == Header::Color ? 6U
                                                                   : ~0U))
    header.transparency = {};
  return Result::Good;
}

/// A set of codes of 1 to 15 bits: which symbol each of them stands for.
class Codes {
public:
  static constexpr int kMostBits = 15;

  /// Make them from how long the code of each symbol is, 0 for those that have none. Not all that
  /// there can be have to be in use only if `may_lack` or if there is no more than one, of one bit.
  bool make(std::span<const uint8_t> lengths, bool may_lack) {
    counts_.fill(0);
    for (const uint8_t length : lengths)
      counts_[length]++;
    counts_[0] = 0;
    int left = 1; // how many codes there would still be
    std::array<uint16_t, kMostBits + 2> first{};
    for (size_t bits = 1; bits <= kMostBits; bits++) {
      left = 2 * left - counts_[bits];
      if (left < 0)
        return false;
      first[bits + 1] = static_cast<uint16_t>(first[bits] + counts_[bits]);
    }
    const bool one = first[kMostBits + 1] == counts_[1] && counts_[1] <= 1;
    if (left > 0 && !may_lack && !one)
      return false;
    for (size_t symbol = 0; symbol < lengths.size(); symbol++) {
      if (lengths[symbol] != 0)
        symbols_[first[lengths[symbol]]++] = static_cast<uint16_t>(symbol);
    }
    // the short ones, which most are, are looked up with the next few bits
    quick_.fill(0);
    uint32_t code = 0;
    size_t index = 0;
    for (uint32_t bits = 1; bits <= kQuickBits; bits++) {
      for (uint32_t i = 0; i < counts_[bits]; i++, code++, index++) {
        uint32_t turned = 0; // (they come with their first bit first)
        for (uint32_t bit = 0; bit < bits; bit++)
          turned |= (code >> bit & 1U) << (bits - 1 - bit);
        const auto entry =
            static_cast<uint16_t>(static_cast<uint32_t>(symbols_[index]) << 4 | bits);
        for (uint32_t at = turned; at < quick_.size(); at += 1U << bits)
          quick_[at] = entry;
      }
      code <<= 1;
    }
    return true;
  }

  /// The symbol that the next bits stand for, and how many of them. No bits if it is none.
  std::pair<int, int> find(uint32_t next) const {
    if (const uint16_t entry = quick_[next % quick_.size()]; entry != 0)
      return {entry >> 4, entry & 15};
    int code = 0, first = 0, index = 0;
    for (int bits = 1; bits <= kMostBits; bits++) {
      code |= static_cast<int>(next & 1);
      next >>= 1;
      const int count = counts_[static_cast<size_t>(bits)];
      if (code - count < first)
        return {symbols_[static_cast<size_t>(index + (code - first))], bits};
      index += count;
      first = (first + count) << 1;
      code <<= 1;
    }
    return {0, 0};
  }

private:
  static constexpr uint32_t kQuickBits = 9;
  std::array<uint16_t, kMostBits + 1> counts_{};
  std::array<uint16_t, 288> symbols_{};
  std::array<uint16_t, 1 << kQuickBits> quick_{}; ///< symbol << 4 | how many bits, or 0
};

/// Unpacks what is in the pieces with the pixels, and makes rows of it.
class Decoder {
public:
  /// @param bits How many a pixel has in the rows that are given: 32, or 8 or 4 for its number.
  Decoder(const Header &header, const Chunks &chunks, const RowFunction &row, int bits)
      : header_(header)
      , chunks_(chunks)
      , input_(chunks.data())
      , row_(row)
      , bits_given_(bits)
      , row_given_((static_cast<size_t>(header.width) * static_cast<size_t>(bits) + 7) / 8)
      , row_size_(header.row_size() + 1) {}

  Result run() {
    // zlib's own header
    const uint32_t method = take(8), flags = take(8);
    if ((method & 15) != 8 || method >> 4 > 7 || (method << 8 | flags) % 31 != 0 || (flags & 32))
      return Result::Damaged;
    // It never looks back by more than there is of the picture.
    const uint64_t all = uint64_t(row_size_) * static_cast<uint64_t>(header_.height);
    window_size_ = static_cast<size_t>(
        std::bit_ceil(std::clamp<uint64_t>(all, 256, uint64_t(256) << (method >> 4))));
    window_ = allocate(window_size_);
    rows_ = allocate(2 * row_size_);
    pixels_ = allocate(row_given_);
    if (window_ == nullptr || rows_ == nullptr || pixels_ == nullptr || !make_table())
      return Result::NoMemory;
    now_ = rows_.get();
    above_ = now_ + row_size_;

    bool last = false;
    while (!last && result_ == Result::Good) {
      last = take(1) != 0;
      switch (take(2)) {
      case 0:
        stored();
        break;
      case 1:
        if (!fixed_) // (there may be very many of these blocks, with next to nothing in them)
          fixed_codes();
        coded();
        break;
      case 2:
        if (own_codes())
          coded();
        else
          damaged();
        break;
      default:
        damaged();
      }
      if (missing_ > 0)
        damaged();
    }
    if (result_ != Result::Good)
      return result_;
    take(filled_ % 8);
    uint32_t sum = 0;
    for (int i = 0; i < 4; i++)
      sum = sum << 8 | take(8);
    if (line_ != header_.height || missing_ > 0 || sum != (sum_b_ << 16 | sum_a_))
      return Result::Damaged;
    return Result::Good;
  }

private:
  void damaged() {
    if (result_ == Result::Good)
      result_ = Result::Damaged;
  }

  // the bits, the lowest of each byte first
  void fill(int bits) {
    while (filled_ < bits) {
      while (input_.empty()) { // they go on in the next piece
        if (!chunks_.next() || chunks_.kind() != kind("IDAT")) {
          missing_ += 8; // 0 from here on
          filled_ += 8;
          input_ = {};
          chunks_ = Chunks({});
          if (filled_ >= bits)
            return;
          continue;
        }
        input_ = chunks_.data();
      }
      bits_ |= static_cast<uint32_t>(input_[0]) << filled_;
      input_ = input_.subspan(1);
      filled_ += 8;
    }
  }
  void drop(int bits) {
    bits_ >>= bits;
    filled_ -= bits;
    // (what was made up has been used only when no more is left than that)
    if (missing_ > 0 && filled_ >= missing_)
      return;
    if (missing_ > 0)
      damaged();
  }
  uint32_t take(int bits) { // up to 16
    if (bits == 0)
      return 0;
    fill(bits);
    const uint32_t value = bits_ & ((1U << bits) - 1);
    drop(bits);
    return value;
  }
  int symbol(const Codes &codes) {
    fill(Codes::kMostBits);
    const auto [found, bits] = codes.find(bits_);
    if (bits == 0)
      damaged();
    drop(bits);
    return found;
  }

  // the three kinds of blocks
  void stored() {
    take(filled_ % 8);
    const uint32_t size = take(16), check = take(16);
    if ((size ^ check) != 0xffff)
      return damaged();
    for (uint32_t i = 0; i < size && result_ == Result::Good; i++)
      put(static_cast<uint8_t>(take(8)));
  }
  void fixed_codes() {
    std::array<uint8_t, 288> lengths;
    std::fill(lengths.begin(), lengths.begin() + 144, uint8_t(8));
    std::fill(lengths.begin() + 144, lengths.begin() + 256, uint8_t(9));
    std::fill(lengths.begin() + 256, lengths.begin() + 280, uint8_t(7));
    std::fill(lengths.begin() + 280, lengths.end(), uint8_t(8));
    symbols_.make(lengths, false);
    std::fill(lengths.begin(), lengths.begin() + 30, uint8_t(5));
    distances_.make(std::span(lengths).first(30), true);
    fixed_ = true;
  }
  bool own_codes() {
    fixed_ = false;
    const uint32_t symbols = take(5) + 257, distances = take(5) + 1, orders = take(4) + 4;
    if (symbols > 286 || distances > 30)
      return false;
    constexpr std::array<uint8_t, 19> kOrder{16, 17, 18, 0, 8,  7, 9,  6, 10, 5,
                                             11, 4,  12, 3, 13, 2, 14, 1, 15};
    std::array<uint8_t, 286 + 30> lengths{};
    for (uint32_t i = 0; i < orders; i++)
      lengths[kOrder[i]] = static_cast<uint8_t>(take(3));
    if (!symbols_.make(std::span(lengths).first(kOrder.size()), false))
      return false;
    lengths.fill(0);
    for (uint32_t i = 0; i < symbols + distances;) {
      const int found = symbol(symbols_);
      if (result_ != Result::Good)
        return false;
      if (found < 16) {
        lengths[i++] = static_cast<uint8_t>(found);
        continue;
      }
      if (found == 16 && i == 0)
        return false;
      const uint8_t again = found == 16 ? lengths[i - 1] : uint8_t(0);
      const uint32_t times = found == 16 ? 3 + take(2) : found == 17 ? 3 + take(3) : 11 + take(7);
      if (i + times > symbols + distances)
        return false;
      std::fill_n(lengths.begin() + i, times, again);
      i += times;
    }
    return lengths[256] != 0 && symbols_.make(std::span(lengths).first(symbols), false) &&
           distances_.make(std::span(lengths).subspan(symbols, distances), false);
  }
  void coded() {
    // what is copied: how long, and from how far back
    constexpr std::array<uint16_t, 29> kLength{3,  4,  5,  6,   7,   8,   9,   10,  11, 13,
                                               15, 17, 19, 23,  27,  31,  35,  43,  51, 59,
                                               67, 83, 99, 115, 131, 163, 195, 227, 258};
    constexpr std::array<uint8_t, 29> kLengthBits{0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
                                                  2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
    constexpr std::array<uint16_t, 30> kDistance{
        1,   2,   3,   4,   5,   7,    9,    13,   17,   25,   33,   49,   65,    97,    129,
        193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
    while (result_ == Result::Good) {
      int found = symbol(symbols_);
      if (found < 256) {
        put(static_cast<uint8_t>(found));
        continue;
      }
      if (found == 256)
        return;
      found -= 257;
      if (found >= static_cast<int>(kLength.size()))
        return damaged();
      const auto of_length = static_cast<size_t>(found);
      const uint32_t length = kLength[of_length] + take(kLengthBits[of_length]);
      const auto of_distance = static_cast<size_t>(symbol(distances_));
      const int bits = std::max(static_cast<int>(of_distance / 2) - 1, 0);
      const size_t distance = kDistance[of_distance] + take(bits);
      if (distance > done_ || distance > window_size_)
        return damaged();
      copy(distance, length);
    }
  }

  /// A byte of the picture's rows.
  void put(uint8_t byte) {
    if (line_ == header_.height)
      return damaged();                           // more than there is
    window_[done_++ & (window_size_ - 1)] = byte; // (a power of two)
    now_[in_row_++] = byte;
    if (in_row_ == row_size_)
      finish_row();
  }
  /// As many as there were before, again. (They may go on into what is only just being copied.)
  void copy(size_t distance, size_t length) {
    while (length > 0 && result_ == Result::Good) {
      if (line_ == header_.height)
        return damaged();
      const size_t count = std::min(length, row_size_ - in_row_), mask = window_size_ - 1;
      uint8_t *const window = window_.get();
      uint8_t *to = now_ + in_row_;
      size_t at = done_;
      for (const size_t end = at + count; at != end; at++) {
        const uint8_t byte = window[(at - distance) & mask];
        window[at & mask] = byte;
        *to++ = byte;
      }
      done_ = at;
      in_row_ += count;
      length -= count;
      if (in_row_ == row_size_)
        finish_row();
    }
  }
  void finish_row() {
    for (size_t i = 0; i < row_size_;) { // (they fit into 32 bits for as many without dividing)
      for (const size_t end = std::min(i + 5552, row_size_); i < end; i++) {
        sum_a_ += now_[i];
        sum_b_ += sum_a_;
      }
      sum_a_ %= 65521;
      sum_b_ %= 65521;
    }
    if (!unfilter())
      return damaged();
    if (bits_given_ == 32)
      to_pixels();
    else if (!to_indices())
      return damaged();
    if (!row_(line_, {pixels_.get(), row_given_}))
      result_ = Result::Stopped;
    line_++;
    in_row_ = 0;
    std::swap(now_, above_);
  }
  /// A row is what is more than in the pixel to the left, or in the one above, or so.
  bool unfilter() const {
    uint8_t *to = now_ + 1;
    const uint8_t *up = above_ + 1;
    const size_t size = row_size_ - 1, back = header_.pixel_size();
    switch (now_[0]) {
    case 0:
      break;
    case 1:
      for (size_t i = back; i < size; i++)
        to[i] = static_cast<uint8_t>(to[i] + to[i - back]);
      break;
    case 2:
      for (size_t i = 0; i < size; i++)
        to[i] = static_cast<uint8_t>(to[i] + up[i]);
      break;
    case 3:
      for (size_t i = 0; i < size; i++)
        to[i] = static_cast<uint8_t>(to[i] + ((i < back ? 0 : to[i - back]) + up[i]) / 2);
      break;
    case 4:
      for (size_t i = 0; i < size; i++) {
        const int left = i < back ? 0 : to[i - back], above = up[i],
                  corner = i < back ? 0 : up[i - back];
        const int by_left = std::abs(above - corner), by_above = std::abs(left - corner),
                  by_corner = std::abs(left + above - 2 * corner);
        const int nearest = by_left <= by_above && by_left <= by_corner ? left
                            : by_above <= by_corner                     ? above
                                                                        : corner;
        to[i] = static_cast<uint8_t>(to[i] + nearest);
      }
      break;
    default:
      return false;
    }
    return true;
  }
  /// What each value of a pixel stands for that is one number of up to 8 bits.
  bool make_table() {
    if (!header_.has_palette() || bits_given_ != 32)
      return true;
    const size_t count = size_t(1) << header_.bits;
    table_ = allocate(4 * count);
    if (table_ == nullptr)
      return false;
    for (size_t value = 0; value < count; value++)
      header_.color(value, table_.get() + 4 * value);
    return true;
  }
  /// The numbers of the colors. False if one is of none that 4 bits can say.
  bool to_indices() {
    const uint8_t *from = now_ + 1;
    uint8_t *to = pixels_.get();
    const int bits = header_.bits;
    if (bits == bits_given_) {
      std::copy_n(from, row_given_, to);
      if (bits == 4 && header_.width % 2 != 0) // (what is beside the last one can be anything)
        to[row_given_ - 1] &= 0xf0;
      return true;
    }
    const uint32_t most = (1U << bits) - 1;
    uint32_t all = 0;
    for (int x = 0, shift = 8 - bits; x < header_.width; x++) {
      const uint32_t value = static_cast<uint32_t>(*from) >> shift & most;
      shift -= bits;
      if (shift < 0) {
        shift = 8 - bits;
        from++;
      }
      all |= value;
      if (bits_given_ == 8)
        *to++ = static_cast<uint8_t>(value);
      else if (x % 2 == 0)
        *to = static_cast<uint8_t>(value << 4);
      else
        *to++ |= static_cast<uint8_t>(value);
    }
    return all >> bits_given_ == 0;
  }
  void to_pixels() {
    const uint8_t *from = now_ + 1;
    uint8_t *to = pixels_.get();
    const uint8_t *const end = to + 4 * static_cast<size_t>(header_.width);
    const size_t step = header_.bits == 16 ? 2 : 1; // (of 16 bits the first 8 are the upper ones)
    if (table_ != nullptr) {
      const int bits = header_.bits;
      const uint32_t most = (1U << bits) - 1;
      // (all four bytes at once, which are where they can be)
      const auto *const table = reinterpret_cast<const Pixel *>(table_.get());
      auto *pixel = reinterpret_cast<Pixel *>(to);
      for (const auto *const last = pixel + header_.width; pixel != last; from++) {
        for (int shift = 8 - bits; shift >= 0 && pixel != last; shift -= bits)
          *pixel++ = table[static_cast<uint32_t>(*from) >> shift & most];
      }
      return;
    }
    switch (header_.kind) {
    case Header::Grey:
      for (; to != end; to += 4, from += step) {
        to[0] = to[1] = to[2] = from[0];
        to[3] = is_clear(from) ? 0 : 255;
      }
      break;
    case Header::GreyAlpha:
      for (; to != end; to += 4, from += 2 * step) {
        to[0] = to[1] = to[2] = from[0];
        to[3] = from[step];
      }
      break;
    case Header::Color:
      for (; to != end; to += 4, from += 3 * step) {
        to[0] = from[0];
        to[1] = from[step];
        to[2] = from[2 * step];
        to[3] = is_clear(from) ? 0 : 255;
      }
      break;
    default:
      for (; to != end; to += 4, from += 4 * step) {
        to[0] = from[0];
        to[1] = from[step];
        to[2] = from[2 * step];
        to[3] = from[3 * step];
      }
    }
  }
  /// Whether a pixel is of the color that is transparent, which has 16 bits for each channel.
  bool is_clear(const uint8_t *pixel) const {
    const uint8_t *clear = header_.transparency.data();
    if (header_.transparency.empty())
      return false;
    for (int c = header_.channels(); c > 0; c--, clear += 2) {
      if (header_.bits == 16 && *pixel++ != clear[0])
        return false;
      if (*pixel++ != clear[1] || (header_.bits == 8 && clear[0] != 0))
        return false;
    }
    return true;
  }

  const Header &header_;
  Chunks chunks_;
  Bytes input_;
  const RowFunction &row_;
  const int bits_given_;   ///< of each pixel
  const size_t row_given_; ///< bytes
  const size_t row_size_;  ///< with the byte that says how it is filtered
  Result result_{Result::Good};

  uint32_t bits_{0};
  int filled_{0};  ///< how many bits there are in it
  int missing_{0}; ///< and how many of those there were not

  Memory window_{}, rows_{}, pixels_{}, table_{};
  size_t window_size_{0};
  size_t done_{0}; ///< how many bytes there were
  uint8_t *now_{nullptr}, *above_{nullptr};
  size_t in_row_{0};
  int line_{0};
  uint32_t sum_a_{1}, sum_b_{0};
  Codes symbols_{}, distances_{};
  bool fixed_{false}; ///< they are those that every file can use
};
} // namespace

std::optional<Info> espp::png::info(std::span<const uint8_t> file) {
  Header header;
  Chunks chunks(file);
  const Result result = read_header(file, header, chunks);
  if (result != Result::Good && result != Result::Unsupported)
    return std::nullopt;
  Info info{.width = header.width, .height = header.height};
  read_colors(header, chunks);
  info.transparent = header.kind == Header::GreyAlpha || header.kind == Header::ColorAlpha ||
                     !header.transparency.empty();
  return info;
}

std::optional<Palette> espp::png::palette(std::span<const uint8_t> file) {
  Header header;
  Chunks chunks(file);
  if (read_header(file, header, chunks) != Result::Good ||
      read_colors(header, chunks) != Result::Good || !header.has_palette())
    return std::nullopt;
  Palette palette;
  palette.count = header.colors();
  palette.opacity.fill(255);
  for (size_t value = 0; value < size_t(1) << header.bits; value++) {
    std::array<uint8_t, 4> color;
    header.color(value, color.data());
    palette.colors[value] = to_rgb565(color.data());
    palette.opacity[value] = color[3];
    if (color[3] < 255)
      palette.opacities = value + 1;
  }
  return palette;
}

namespace {
/// @param bits What the rows are to be: 32 for four bytes for each pixel, or 8 or 4 for a number.
Result decode_rows(Bytes file, const RowFunction &row, int bits) {
  Header header;
  Chunks chunks(file);
  Result result = read_header(file, header, chunks);
  if (result == Result::Good)
    result = read_colors(header, chunks);
  if (result != Result::Good)
    return result;
  if (bits != 32 && (!header.has_palette() || header.colors() > size_t(1) << bits))
    return Result::Unsupported;
  if (!row)
    return Result::Stopped;
  // (it is too large for the stack of a task)
  static_assert(alignof(Decoder) <= alignof(std::max_align_t));
  const Memory memory = allocate(sizeof(Decoder));
  if (memory == nullptr)
    return Result::NoMemory;
  struct Destroy {
    void operator()(Decoder *decoder) const { std::destroy_at(decoder); }
  };
  const std::unique_ptr<Decoder, Destroy> decoder(::new (memory.get())
                                                      Decoder(header, chunks, row, bits));
  return decoder->run();
}
} // namespace

Result espp::png::decode(std::span<const uint8_t> file, const RowFunction &row) {
  return decode_rows(file, row, 32);
}
Result espp::png::decode_indices(std::span<const uint8_t> file, const RowFunction &row, int bits) {
  return bits == 8 || bits == 4 ? decode_rows(file, row, bits) : Result::Unsupported;
}
