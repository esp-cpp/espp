#pragma once

// The little JSON that the web page of the provisioning needs. It is in a file of
// its own for the host test.

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <cstdio>
#include <map>
#include <optional>
#include <string>
#include <string_view>

namespace espp::provisioning_detail {
/// How many bytes does the character at the start of the text have, as UTF-8? 0 if it is
/// not UTF-8.
inline size_t utf8_size(std::string_view text) {
  const auto byte = [&](size_t i) -> uint32_t {
    return i < text.size() ? static_cast<unsigned char>(text[i]) : 0;
  };
  const uint32_t first = byte(0);
  const size_t size = first < 0x80 ? 1 : first < 0xC0 ? 0 : first < 0xE0 ? 2 : first < 0xF0 ? 3 : 4;
  if (size < 2)
    return size;
  uint32_t code = first & (0x7F >> size);
  for (size_t i = 1; i < size; i++) {
    if ((byte(i) & 0xC0) != 0x80)
      return 0;
    code = code << 6 | (byte(i) & 0x3F);
  }
  const uint32_t least = size == 2 ? 0x80 : size == 3 ? 0x800 : 0x10000;
  return first < 0xF8 && code >= least && code <= 0x10FFFF && (code < 0xD800 || code > 0xDFFF)
             ? size
             : 0;
}

/// Escape a text, to put it between the quotation marks of a JSON string.
/// @details The name of a network does not have to be UTF-8, but JSON does. A byte that
///          is not becomes half of a character, \udc80 to \udcff, which stands for nothing
///          else. The page sends it back like that, and parse_json_object() makes the byte
///          of it again.
inline std::string json_escape(const std::string &str) {
  std::string escaped;
  escaped.reserve(str.size());
  for (size_t at = 0; at < str.size(); at++) {
    const char c = str[at];
    switch (c) {
    case '"':
      escaped += "\\\"";
      break;
    case '\\':
      escaped += "\\\\";
      break;
    case '\b':
      escaped += "\\b";
      break;
    case '\f':
      escaped += "\\f";
      break;
    case '\n':
      escaped += "\\n";
      break;
    case '\r':
      escaped += "\\r";
      break;
    case '\t':
      escaped += "\\t";
      break;
    default:
      if (static_cast<unsigned char>(c) < 0x20) {
        // Control characters - escape as \uXXXX
        char buf[7];
        snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned char>(c));
        escaped += buf;
      } else if (const size_t size = utf8_size(std::string_view(str).substr(at)); size > 0) {
        escaped.append(str, at, size);
        at += size - 1;
      } else {
        char buf[7];
        snprintf(buf, sizeof(buf), "\\udc%02x", static_cast<unsigned char>(c));
        escaped += buf;
      }
    }
  }
  return escaped;
}

/// Append a character as UTF-8.
inline void append_utf8(std::string &text, uint32_t code) {
  const auto append = [&text](uint32_t byte) { text += static_cast<char>(byte); };
  if (code < 0x80) {
    append(code);
  } else if (code < 0x800) {
    append(0xC0 | code >> 6);
    append(0x80 | (code & 0x3F));
  } else if (code < 0x10000) {
    append(0xE0 | code >> 12);
    append(0x80 | (code >> 6 & 0x3F));
    append(0x80 | (code & 0x3F));
  } else {
    append(0xF0 | code >> 18);
    append(0x80 | (code >> 12 & 0x3F));
    append(0x80 | (code >> 6 & 0x3F));
    append(0x80 | (code & 0x3F));
  }
}

/// Is this a number as JSON writes it, such as -1.5e3?
inline bool is_json_number(std::string_view text) {
  size_t at = 0;
  const auto take = [&](std::string_view any_of) {
    if (at >= text.size() || any_of.find(text[at]) == std::string_view::npos)
      return false;
    at++;
    return true;
  };
  const auto take_digits = [&]() {
    const auto end = std::min(text.find_first_not_of("0123456789", at), text.size());
    const bool any = end > at;
    at = end;
    return any;
  };
  take("-");
  if (!take("0") && !take_digits())
    return false;
  if (take(".") && !take_digits())
    return false;
  if (take("eE")) {
    take("+-");
    if (!take_digits())
      return false;
  }
  return at == text.size();
}

/// A value in a JSON object.
struct JsonValue {
  std::string text;      ///< A string without its quotation marks and escapes. A number, true,
                         ///< false or null as it is in the JSON.
  bool is_string{false}; ///< Is it a string?
};

/// The values of a JSON object by their names.
using JsonObject = std::map<std::string, JsonValue>;

/// Get a string from an object.
/// @return The string. It is empty if there is none with this name, also if there is
///         something else, such as null.
inline std::string get_string(const JsonObject &object, const std::string &name) {
  const auto value = object.find(name);
  return value != object.end() && value->second.is_string ? value->second.text : std::string();
}

/// Is there a true with this name in an object? (The string "true" is none.)
inline bool is_true(const JsonObject &object, const std::string &name) {
  const auto value = object.find(name);
  return value != object.end() && !value->second.is_string && value->second.text == "true";
}

/// Parse a JSON object whose values are strings, numbers, true, false or null.
/// @param json The text. Bytes in its strings that are not UTF-8 are taken as they are.
/// @return The object. Or std::nullopt if it is something else, for example an object
///         with arrays or objects in it, or a string with a zero.
inline std::optional<JsonObject> parse_json_object(std::string_view json) {
  size_t at = 0;
  const auto skip_space = [&]() {
    while (at < json.size() && std::string_view(" \t\r\n").find(json[at]) != std::string_view::npos)
      at++;
  };
  // is this the next character, apart from space?
  const auto take = [&](char c) {
    skip_space();
    if (at >= json.size() || json[at] != c)
      return false;
    at++;
    return true;
  };
  const auto parse_hex = [&]() -> std::optional<uint32_t> {
    uint32_t value = 0;
    if (json.size() - at < 4)
      return std::nullopt;
    const char *end = json.data() + at + 4;
    const auto result = std::from_chars(json.data() + at, end, value, 16);
    if (result.ec != std::errc{} || result.ptr != end)
      return std::nullopt;
    at += 4;
    return value;
  };
  // after its first quotation mark
  const auto parse_string = [&]() -> std::optional<std::string> {
    std::string text;
    while (at < json.size()) {
      const char c = json[at++];
      if (c == '"')
        return text;
      if (static_cast<unsigned char>(c) < 0x20)
        return std::nullopt; // has to be escaped
      if (c != '\\') {
        text += c;
        continue;
      }
      if (at >= json.size())
        return std::nullopt;
      const char escaped = json[at++];
      switch (escaped) {
      case '"':
      case '\\':
      case '/':
        text += escaped;
        break;
      case 'b':
        text += '\b';
        break;
      case 'f':
        text += '\f';
        break;
      case 'n':
        text += '\n';
        break;
      case 'r':
        text += '\r';
        break;
      case 't':
        text += '\t';
        break;
      case 'u': {
        auto code = parse_hex();
        // (a name or a password would end at a zero for what takes it as a C string)
        if (!code || *code == 0)
          return std::nullopt;
        if (*code >= 0xDC80 && *code <= 0xDCFF) {
          text += static_cast<char>(*code - 0xDC00); // see json_escape()
          break;
        }
        if (*code >= 0xDC00 && *code <= 0xDFFF)
          return std::nullopt; // the second half of a character, without the first
        if (*code >= 0xD800 && *code < 0xDC00) {
          // a character beyond 0xFFFF is two of them
          if (json.substr(at, 2) != "\\u")
            return std::nullopt;
          at += 2;
          const auto low = parse_hex();
          if (!low || *low < 0xDC00 || *low > 0xDFFF)
            return std::nullopt;
          code = 0x10000 + ((*code - 0xD800) << 10) + (*low - 0xDC00);
        }
        append_utf8(text, *code);
        break;
      }
      default:
        return std::nullopt;
      }
    }
    return std::nullopt;
  };

  JsonObject values;
  if (!take('{'))
    return std::nullopt;
  if (!take('}')) {
    do {
      if (!take('"'))
        return std::nullopt;
      const auto name = parse_string();
      if (!name || !take(':'))
        return std::nullopt;
      if (take('"')) {
        const auto text = parse_string();
        if (!text)
          return std::nullopt;
        values[*name] = {*text, true};
      } else {
        const auto end = json.find_first_of(" \t\r\n,}", at);
        const auto text = json.substr(at, end == std::string_view::npos ? end : end - at);
        if (text != "true" && text != "false" && text != "null" && !is_json_number(text))
          return std::nullopt;
        values[*name] = {std::string(text), false};
        at += text.size();
      }
    } while (take(','));
    if (!take('}'))
      return std::nullopt;
  }
  skip_space();
  return at == json.size() ? std::optional(values) : std::nullopt;
}
} // namespace espp::provisioning_detail
