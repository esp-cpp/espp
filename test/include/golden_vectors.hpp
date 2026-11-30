#pragma once

// Golden vectors shared by a component's C++ host test and its web app's JS
// test: one file per protocol, next to the C++ test, with one message per line
//
//   name <TAB> h2d|d2h <TAB> type (hex) <TAB> payload (hex) <TAB> value (JSON)
//
// where the JSON is the value as the web app's JS codec represents it. The C++
// test builds the catalogue from the protocol's encoders, checks the committed
// file still matches it (check_vectors_file), and regenerates it from a
// skipped test case (write_vectors_file); the JS test decodes each d2h payload
// to its JSON and encodes each h2d JSON to its payload. See test/README.md.

#include <cstdint>
#include <cstdio>
#include <fstream>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>

namespace espp::test {

/// One message: its payload bytes and its value as the JS codec represents it.
struct GoldenVector {
  std::string name;
  bool device_to_host{false}; ///< d2h (a reply or event) or h2d (a request)
  uint8_t type{0};
  std::vector<uint8_t> payload;
  std::string json;
};

inline std::string to_hex(std::span<const uint8_t> bytes) {
  std::string out;
  char buf[3];
  for (const uint8_t b : bytes) {
    std::snprintf(buf, sizeof(buf), "%02x", b);
    out += buf;
  }
  return out;
}

/// JSON helpers for building a vector's value.
inline std::string json_num(long long v) { return std::to_string(v); }
inline std::string json_bool(bool v) { return v ? "true" : "false"; }
inline std::string json_str(std::string_view s) {
  std::string out = "\"";
  for (const char c : s) {
    if (c == '"' || c == '\\')
      out += '\\';
    out += c;
  }
  return out + "\"";
}

inline std::string vector_line(const GoldenVector &v) {
  char type[3];
  std::snprintf(type, sizeof(type), "%02x", v.type);
  return v.name + "\t" + (v.device_to_host ? "d2h" : "h2d") + "\t" + type + "\t" +
         to_hex(v.payload) + "\t" + v.json;
}

/// The committed file (in the test's working directory, its source directory
/// under ctest) holds exactly these vectors, in order.
inline void check_vectors_file(const char *path, const std::vector<GoldenVector> &vectors) {
  std::ifstream in(path);
  REQUIRE_MESSAGE(in.good(), "no ", path,
                  " in the working directory (ctest runs the test from its "
                  "source directory)");
  std::vector<std::string> lines;
  for (std::string line; std::getline(in, line);)
    if (!line.empty() && line[0] != '#')
      lines.push_back(line);
  REQUIRE_MESSAGE(lines.size() == vectors.size(), path,
                  " is stale: regenerate it (the test's \"generate the vectors file\" case)");
  for (size_t i = 0; i < vectors.size(); i++) {
    CAPTURE(vectors[i].name);
    CHECK(lines[i] == vector_line(vectors[i]));
  }
}

/// Rewrite the file from the catalogue; `header` lines are written as comments.
inline void write_vectors_file(const char *path, std::string_view header,
                               const std::vector<GoldenVector> &vectors) {
  std::ofstream out(path);
  REQUIRE(out.good());
  size_t start = 0;
  while (start < header.size()) {
    const size_t end = header.find('\n', start);
    const auto line =
        header.substr(start, end == std::string_view::npos ? header.npos : end - start);
    out << "# " << line << "\n";
    if (end == std::string_view::npos)
      break;
    start = end + 1;
  }
  out << "# name\tdirection\ttype\tpayload\tvalue (JSON)\n";
  for (const auto &v : vectors)
    out << vector_line(v) << "\n";
}

} // namespace espp::test
