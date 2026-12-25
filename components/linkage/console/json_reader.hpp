#pragma once

// A small JSON reader for the espp.linkage/1 files the linkage console opens
// (console_json.hpp writes them). Strict: what is not JSON is refused, and so is
// an object that has a key twice, since one of the two would be ignored. (A browser's
// JSON.parse() keeps the last, so it has to be given the file's own text.)

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace espp::linkage_console::detail {
/// A JSON value.
struct JsonValue {
  enum class Kind : uint8_t { Null, Boolean, Number, String, Array, Object };
  Kind kind{Kind::Null};
  bool boolean{false};
  double number{0};
  std::string text{};              ///< a string's
  std::vector<JsonValue> items{};  ///< an array's, or an object's values
  std::vector<std::string> keys{}; ///< an object's, one for each of `items`

  bool is(const Kind &k) const { return kind == k; }
  /// An object's value, or nullptr when it has no such key.
  const JsonValue *find(std::string_view key) const {
    const auto found = std::find(keys.begin(), keys.end(), key);
    return found == keys.end() ? nullptr : &items[static_cast<size_t>(found - keys.begin())];
  }
};

/// Parses one JSON text.
class JsonReader {
public:
  /// The value a text holds, or nothing when it cannot be read: \p problem says why.
  static std::optional<JsonValue> parse(std::string_view text, std::string *problem = nullptr) {
    JsonReader reader(text);
    JsonValue root;
    bool good = reader.value(root, 0);
    reader.space();
    good = good && reader.at_ == text.size();
    if (good)
      return root;
    if (problem != nullptr)
      *problem = reader.problem_.empty() ? "it is not JSON" : reader.problem_;
    return std::nullopt;
  }

protected:
  static constexpr int kDeepest = 32; ///< objects and arrays in each other

  explicit JsonReader(std::string_view text)
      : text_(text) {}

  bool more() const { return at_ < text_.size(); }
  void space() {
    while (more() &&
           (text_[at_] == ' ' || text_[at_] == '\t' || text_[at_] == '\n' || text_[at_] == '\r'))
      at_++;
  }
  /// Skip a character, if it is next.
  bool take(char c) {
    if (!more() || text_[at_] != c)
      return false;
    at_++;
    return true;
  }
  bool word(std::string_view w) {
    if (text_.substr(at_, w.size()) != w)
      return false;
    at_ += w.size();
    return true;
  }

  bool value(JsonValue &out, int depth) {
    space();
    if (!more())
      return false;
    if (depth > kDeepest) {
      problem_ = "it has lists and objects more than 32 deep in each other";
      return false;
    }
    switch (text_[at_]) {
    case '{':
      return object(out, depth);
    case '[':
      return array(out, depth);
    case '"':
      out.kind = JsonValue::Kind::String;
      return string(out.text);
    case 't':
    case 'f':
      out.kind = JsonValue::Kind::Boolean;
      out.boolean = text_[at_] == 't';
      return word(out.boolean ? "true" : "false");
    case 'n':
      return word("null");
    default:
      out.kind = JsonValue::Kind::Number;
      return number(out.number);
    }
  }

  bool object(JsonValue &out, int depth) {
    out.kind = JsonValue::Kind::Object;
    at_++;
    space();
    if (take('}'))
      return true;
    do {
      std::string key;
      space();
      if (!more() || text_[at_] != '"' || !string(key))
        return false;
      if (out.find(key) != nullptr) {
        problem_ = "\"" + key + "\" is in it twice";
        return false;
      }
      space();
      if (!take(':'))
        return false;
      out.keys.push_back(std::move(key));
      if (!value(out.items.emplace_back(), depth + 1))
        return false;
      space();
    } while (take(','));
    return take('}');
  }

  bool array(JsonValue &out, int depth) {
    out.kind = JsonValue::Kind::Array;
    at_++;
    space();
    if (take(']'))
      return true;
    do {
      if (!value(out.items.emplace_back(), depth + 1))
        return false;
      space();
    } while (take(','));
    return take(']');
  }

  /// One or more digits.
  bool digits() {
    const size_t start = at_;
    while (more() && text_[at_] >= '0' && text_[at_] <= '9')
      at_++;
    return at_ > start;
  }
  bool number(double &out) {
    const size_t start = at_;
    take('-');
    if (!take('0') && !digits())
      return false;
    if (take('.') && !digits())
      return false;
    if (more() && (text_[at_] == 'e' || text_[at_] == 'E')) {
      at_++;
      if (!take('+'))
        take('-');
      if (!digits())
        return false;
    }
    out = std::strtod(std::string(text_.substr(start, at_ - start)).c_str(), nullptr);
    if (std::isfinite(out))
      return true;
    problem_ = "it has a number that is too large";
    return false;
  }

  /// Four hexadecimal digits.
  bool code_unit(uint32_t &out) {
    out = 0;
    for (int i = 0; i < 4; i++, at_++) {
      if (!more())
        return false;
      const char c = text_[at_];
      uint32_t digit = 0;
      if (c >= '0' && c <= '9')
        digit = static_cast<uint32_t>(c - '0');
      else if (c >= 'a' && c <= 'f')
        digit = static_cast<uint32_t>(c - 'a') + 10;
      else if (c >= 'A' && c <= 'F')
        digit = static_cast<uint32_t>(c - 'A') + 10;
      else
        return false;
      out = out * 16 + digit;
    }
    return true;
  }
  static void append_utf8(std::string &out, uint32_t code) {
    const auto byte = [&](uint32_t b) { out += static_cast<char>(static_cast<uint8_t>(b)); };
    if (code < 0x80) {
      byte(code);
    } else if (code < 0x800) {
      byte(0xC0 | (code >> 6));
      byte(0x80 | (code & 0x3F));
    } else if (code < 0x10000) {
      byte(0xE0 | (code >> 12));
      byte(0x80 | ((code >> 6) & 0x3F));
      byte(0x80 | (code & 0x3F));
    } else {
      byte(0xF0 | (code >> 18));
      byte(0x80 | ((code >> 12) & 0x3F));
      byte(0x80 | ((code >> 6) & 0x3F));
      byte(0x80 | (code & 0x3F));
    }
  }
  /// What follows a backslash and a u: one code unit, or a pair of them. Half of a pair, which
  /// a browser may write, is the character for what cannot be shown.
  bool escaped_code(std::string &out) {
    uint32_t code = 0;
    if (!code_unit(code))
      return false;
    if (code >= 0xD800 && code < 0xDC00) {
      const size_t after = at_;
      uint32_t low = 0;
      if (word("\\u") && code_unit(low) && low >= 0xDC00 && low < 0xE000)
        code = 0x10000 + ((code - 0xD800) << 10) + (low - 0xDC00);
      else
        at_ = after; // what follows is something else, read next
    }
    append_utf8(out, code >= 0xD800 && code < 0xE000 ? 0xFFFD : code);
    return true;
  }
  bool escape(std::string &out) {
    if (!more())
      return false;
    constexpr std::string_view names = "\"\\/bfnrt", characters = "\"\\/\b\f\n\r\t";
    const char c = text_[at_++];
    if (c == 'u')
      return escaped_code(out);
    const size_t which = names.find(c);
    if (which == std::string_view::npos)
      return false;
    out += characters[which];
    return true;
  }
  bool string(std::string &out) {
    at_++; // its opening quote
    while (more()) {
      const char c = text_[at_++];
      if (c == '"')
        return true;
      if (static_cast<uint8_t>(c) < 0x20)
        return false;
      if (c != '\\')
        out += c;
      else if (!escape(out))
        return false;
    }
    return false;
  }

  std::string_view text_;
  size_t at_{0};
  std::string problem_{}; ///< what is wrong with one that is JSON all the same
};
} // namespace espp::linkage_console::detail
