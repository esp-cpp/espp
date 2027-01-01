# Base Component

[![Badge](https://components.espressif.com/components/espp/base_component/badge.svg)](https://components.espressif.com/components/espp/base_component)

The `espp::BaseComponent` provides a simple base class for the components in the
ESP-CPP package. It gives a class a logger with a tag and a level, and the
functions to change its log output from outside, which are then the same for
every component.

It is not required to use the `BaseComponent` class, but it is recommended to
use as it provides a standardized API for logging and log management.

## Features

- A protected `logger_` (an `espp::Logger`) for the class that derives from it.
- Protected constructors that take a tag and a level, or a whole
  `espp::Logger::Config`.
- `set_log_level()` and `get_log_level()` change and read the level at run time
  (`set_log_verbosity()` and `get_log_verbosity()` are the same).
- `set_log_rate_limit()` sets the limit for the `_rate_limited` functions of the
  logger.
- `get_name()` returns the tag.
- `set_log_tag()` changes the tag, if `Mutable tag` is turned on for the logger
  in menuconfig. It is off by default, and the function does not compile then.

## Usage

```cpp
#include "base_component.hpp"

class Counter : public espp::BaseComponent {
public:
  struct Config {
    int step = 1;
    espp::Logger::Verbosity log_level = espp::Logger::Verbosity::WARN;
  };

  explicit Counter(const Config &config)
      : BaseComponent("Counter", config.log_level)
      , step_(config.step) {}

  void count() {
    value_ += step_;
    logger_.info("value: {}", value_);
  }

protected:
  int step_;
  int value_{0};
};

Counter counter({.step = 2, .log_level = espp::Logger::Verbosity::INFO});
counter.count(); // logs the value

counter.set_log_level(espp::Logger::Verbosity::ERROR);
counter.count(); // logs nothing
```

The constructors are protected, so a `BaseComponent` can only be made as the
base of another class.
