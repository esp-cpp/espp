#pragma once

// a menu that nobody uses in the test

#include <ostream>
#include <string>
#include <vector>

namespace cli {
struct Menu {
  Menu(const std::string &, const std::string &) {}
  template <typename Function> void Insert(const char *, const Function &, const char * = "") {}
  template <typename Function>
  void Insert(const char *, const std::vector<std::string> &, const Function &, const char * = "") {
  }
};
} // namespace cli
