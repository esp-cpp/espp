# Logger Component

[![Badge](https://components.espressif.com/components/espp/logger/badge.svg)](https://components.espressif.com/components/espp/logger)

The logger provides a cross-platform wrapper around `libfmt` for providing
configurable log output with different levels that can be turned on / off at
runtime. Every `espp::Logger` has its own tag and its own level, so one part of
a program can log more than the others. Levels that are never needed can also be
compiled out, which saves code size.

## Features

- Levels `DEBUG`, `INFO`, `WARN`, `ERROR` and `NONE` (`Logger::Verbosity`), set
  in the `Config` or later with `set_verbosity()`.
- `debug()`, `info()`, `warn()` and `error()` take a `libfmt` format string and
  its arguments, and print in gray, green, yellow and red.
- `debug_rate_limited()`, `info_rate_limited()`, `warn_rate_limited()` and
  `error_rate_limited()` print at most once per `rate_limit`, for logging in a
  fast loop.
- Each line starts with the tag and the time since boot in seconds;
  `set_include_time()` turns the time on or off.
- `move_up()`, `clear_line()`, `clear_screen()`, `move_to()` and a few more move
  the cursor of the terminal, for example to rewrite a line in place.
- In menuconfig, `ESPP Logger` has the highest level that is compiled in,
  whether the cursor functions exist, and whether `set_tag()` may change the tag
  of an existing logger (off by default, since it costs RAM for every logger).

## Usage

```cpp
#include <chrono>

#include "logger.hpp"

using namespace std::chrono_literals;

espp::Logger logger({
    .tag = "sensor",
    .rate_limit = 500ms,
    .level = espp::Logger::Verbosity::INFO,
});

float volts = 3.3f;
logger.debug("not printed, DEBUG is below INFO");
logger.info("supply: {:.2f} V", volts);
logger.warn("retry {} of {}", 1, 3);
logger.error("read failed: {}", "timeout");

// at most one line every 500 ms
for (int i = 0; i < 1000; i++) {
  logger.info_rate_limited("loop {}", i);
}

// the level can change at any time
logger.set_verbosity(espp::Logger::Verbosity::DEBUG);
logger.debug("printed now, the level is {}", logger.get_verbosity());
```

The format string is read when the line is logged, not by the compiler, so a
placeholder without an argument is an error at run time. All the
`_rate_limited` functions of one logger share one limit.

## Example

The [example](./example) shows how to use the `logger` component to format and
log data to the console.
