# Ping Component

[![Badge](https://components.espressif.com/components/espp/ping/badge.svg)](https://components.espressif.com/components/espp/ping)

A C++ wrapper around `esp_ping` providing a functional callback interface and an
optional CLI menu. It sends ICMP echo requests (pings) to another host, and
tells you about each reply and about the losses. The host is a name or an IPv4
address.

## Features

- Simple config with target host, count, interval, timeout, data size, TTL
  (time to live) and type of service. Setters such as `set_target_host()` and
  `set_count()` change it for the next session.
- `run()` blocks until the session is done; `run_async()` starts it and returns.
  `is_running()` and `stop()` are for a session in the background.
- `std::function` callbacks for session start, per-reply, timeout, and end
- `get_stats()` returns the packets sent and received, the loss, and the
  average, minimum and maximum round-trip time.
- `Ping::Menu` is a CLI submenu for quick testing and integration alongside
  other menus.

## Usage

```cpp
#include "ping.hpp"

// the application has to be connected to a network already
espp::Ping ping({
    .session = {.target_host = "1.1.1.1", .count = 5},
    .callbacks =
        {
            .on_session_start = []() { fmt::print("Session started\n"); },
            .on_reply =
                [](uint32_t seq, uint32_t ttl, uint32_t time_ms, uint32_t bytes) {
                  fmt::print("Reply: seq={} ttl={} time={}ms bytes={}\n", seq, ttl, time_ms,
                             bytes);
                },
            .on_timeout = []() { fmt::print("Request timed out\n"); },
            .on_end =
                [](const espp::Ping::Stats &stats) { fmt::print("Session ended: {}\n", stats); },
        },
});

std::error_code ec;
if (!ping.run(ec)) {
  fmt::print("Ping failed to start: {}\n", ec.message());
}
```

The callbacks run in the task of the ping session. They can use the object, and
also stop the session. With a `count` of 0 it goes on until `stop()` is called,
which ends it at once: `on_end` is called from there, and no callback after it.
A callback that prints needs about 4 KB of stack, and more for other things: see
`task_stack_size`.

## Example

The [example](./example) directory contains a simple example demonstrating the
use of the `Ping` component and how it can be used with a CLI menu.
