#include <atomic>
#include <string>
#include <thread>
#include <type_traits>

#include <doctest/doctest.h>

#include "base_component.hpp"
#include "logger.hpp"

TEST_CASE("get_tag() and get_name() return the tag by value") {
  // a reference would dangle once a concurrent set_tag() replaced the string
  static_assert(
      std::is_same_v<decltype(std::declval<const espp::Logger &>().get_tag()), std::string>);
  static_assert(std::is_same_v<decltype(std::declval<const espp::BaseComponent &>().get_name()),
                               std::string>);
  espp::Logger logger({.tag = "first"});
  CHECK(logger.get_tag() == "first");
}

#if ESPP_LOGGER_MUTABLE_TAG
TEST_CASE("copying and reading the tag while another thread changes it") {
  // short tags fit the small-string buffer and long ones do not, so set_tag()
  // switches between them and reallocates: an unlocked read would see a
  // half-written or freed string (and ASan / TSan would flag it)
  const std::string short_tag = "short";
  const std::string long_tag(64, 'L');
  espp::Logger logger({.tag = short_tag});
  std::atomic<bool> done{false};
  std::thread writer([&] {
    for (int i = 0; i < 20000; i++)
      logger.set_tag(i % 2 ? long_tag : short_tag);
    done = true;
  });
  size_t reads = 0;
  do {
    espp::Logger copy(logger);
    const auto tag = copy.get_tag();
    CHECK((tag == short_tag || tag == long_tag));
    const auto direct = logger.get_tag();
    CHECK((direct == short_tag || direct == long_tag));
    reads++;
  } while (!done);
  writer.join();
  CHECK(reads > 0);
}
#endif
