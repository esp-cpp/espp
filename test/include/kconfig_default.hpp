#pragma once

// The `default` of a component's Kconfig option, for host tests that check
// test/include/sdkconfig.h carries the same value as the Kconfig:
//
//   CHECK(CONFIG_AS5600_MIN_DIFF == kconfig_default("../Kconfig", "AS5600_MIN_DIFF"));
//
// (the test runs from its own directory, so a component's Kconfig is
// "../Kconfig"). Only plain integer defaults are supported.

#include <fstream>
#include <regex>
#include <sstream>
#include <string>

#include <doctest/doctest.h>

inline int kconfig_default(const char *path, const std::string &option) {
  const std::string file(path); // (doctest would print a const char * as a pointer)
  std::ifstream in(file);
  REQUIRE_MESSAGE(in.good(), "cannot open ", file, " (the test runs from its own directory)");
  std::stringstream text;
  text << in.rdbuf();
  std::smatch m;
  const std::string s = text.str();
  const std::regex re("config " + option + "\\b[\\s\\S]*?\\n\\s*default\\s+(\\S+)");
  REQUIRE_MESSAGE(std::regex_search(s, m, re), "no default for ", option, " in ", file);
  return std::stoi(m[1]);
}
