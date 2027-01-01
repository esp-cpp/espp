# Iperf Menu Component

[![Badge](https://components.espressif.com/components/espp/iperf_menu/badge.svg)](https://components.espressif.com/components/espp/iperf_menu)

The `iperf_menu` component provides a menu for the `espressif/iperf` component.
It enables you to use the `iperf` network performance testing tool on your ESP
device from the command line, using the `cli` component. `iperf` measures the
bandwidth between two hosts: one of them runs as the server, the other one as
the client.

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [Iperf Menu Component](#iperf-menu-component)
  - [Features](#features)
  - [Usage](#usage)
  - [Menu Functions:](#menu-functions)
  - [Example](#example)

<!-- markdown-toc end -->

## Features

- `get()` returns the menu, to insert it into a menu of your application.
- Runs an iperf client (`client`) or an iperf server (`server`), and stops a
  running test (`abort`).
- Tests with TCP (the default) or UDP, and with IPv6 if the `iperf` component
  was built with it.
- The reporting interval, the duration, the buffer length and the unit of the
  output can be set, and are kept for the next tests.
- All commands are member functions too, such as `iperf_client()` and
  `iperf_server()`, which write their messages to a `std::ostream`.

## Usage

```cpp
#include "iperf_menu.hpp"
#include "wifi_sta.hpp"
#include "wifi_sta_menu.hpp"

// with an empty SSID, the network used last is connected again
espp::WifiSta wifi_sta({
    .ssid = "",
    .password = "",
    .num_connect_retries = 5,
    .on_got_ip =
        [](ip_event_got_ip_t *eventdata) {
          fmt::print("got IP: {}.{}.{}.{}\n", IP2STR(&eventdata->ip_info.ip));
        },
});
espp::WifiStaMenu sta_menu(wifi_sta);
espp::IperfMenu iperf_menu;

auto root_menu = std::make_unique<cli::Menu>("example");
root_menu->Insert(sta_menu.get());
root_menu->Insert(iperf_menu.get());
cli::Cli cli(std::move(root_menu));
cli::SetColor();

// run the command line, until the user enters "exit"
espp::Cli input(cli);
input.SetInputHistorySize(10);
input.Start();
```

The commands of the menu use the `IperfMenu` object, so it has to live as long
as the menu is in use.

## Menu Functions:

The `iperf_menu` component provides a simple command-line interface (CLI) for
interacting with the `iperf` tool. The available commands are:

```console
iperf> help
Commands available:
 - help
	This help message
 - exit
	Quit the session
 - udp
	Get the current UDP mode setting.
 - udp <udp>
	Set the UDP mode for iperf tests.
 - tcp
	Get the current TCP mode setting.
 - tcp <tcp>
	Set the TCP mode for iperf tests. This will disable UDP mode.
 - ipv6
	Get the current IPv6 setting.
 - ipv6 <ipv6>
	Set the IPv6 mode for iperf tests.
 - interval
	Get the current reporting interval setting.
 - interval <interval>
	Set the reporting interval for iperf tests.
 - time
	Get the current time (duration) setting.
 - time <time>
	Set the time for iperf tests.
 - format
	Get the current formatting setting (kibits/sec or mbits/sec).
 - format <format>
	Set the output format for iperf tests.
 - length
	Get the current buffer length setting.
 - length <length>
	Set the buffer length for iperf tests.
 - abort
	Abort the current iperf test if running. This will stop the test and print a message.
 - client <host>
	Run an iperf client, connecting to the specified host, using the default port.
 - client <host> <port>
	Run an iperf client, connecting to the specified host and port.
 - client <host> <port> <bandwidth>
	Run an iperf client, connecting to the specified host and port. Limits the bandwidth to the specified one, or not at all if it is <= 0.
 - server
	Run an iperf server listening with the default port.
 - server <source>
	Run an iperf server listening on the specified source IP address with the default port.
 - server <source> <port>
	Run an iperf server listening on the specified source IP address and port.
 - example
	(menu)
```

The `host` and the `source` are IP addresses. The third parameter of `client` is
the bandwidth limit, for tests with UDP.

![CleanShot 2025-07-07 at 15 29 33](https://github.com/user-attachments/assets/da0f1b47-3db5-4ec4-8673-f8a61fa736e3)

## Example

The [example](./example) shows the use of the `espp::IperfMenu` (using WiFi station). 

