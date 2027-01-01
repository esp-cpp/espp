# Provisioning Component

[![Badge](https://components.espressif.com/components/espp/provisioning/badge.svg)](https://components.espressif.com/components/espp/provisioning)

The `Provisioning` component provides a web-based WiFi configuration system
for ESP32 devices. It creates a temporary WiFi access point with an embedded
web server, allowing users to scan for available networks, test credentials,
and save configuration through a mobile-friendly interface.

## Features

- Creates temporary WiFi AP with configurable SSID and password (`ap_ssid`,
  `ap_password`). Part of the MAC address can be appended to the SSID.
- Embedded web server with responsive HTML interface
- Network scanning with signal strength indication
- Manual SSID entry option for hidden networks
- Credential validation before saving (tests actual connection)
- Manages stored credentials (view, delete, reconnect) of several networks
- Automatic AP shutdown after the user has finished the setup
  (`auto_shutdown_ap`)
- NVS-based persistent storage
- The `on_provisioned` callback gets the SSID and the password.
- `start()`, `stop()`, `is_active()`, `is_provisioned()` (a connection was
  successful) and `is_completed()` (the user finished the setup)

## Usage

```cpp
#include <chrono>
#include <thread>

#include "nvs.hpp"
#include "provisioning.hpp"

// WiFi and the stored credentials need NVS
std::error_code ec;
espp::Nvs nvs;
nvs.init(ec);
if (ec) {
  fmt::print("Failed to initialize NVS: {}\n", ec.message());
  return;
}

espp::Provisioning provisioning({
    .ap_ssid = "ESP-Prov",
    .ap_password = "change me", // at least 8 characters, best a different one for each device
    .device_name = "My Device",
    .on_provisioned =
        [](const std::string &ssid, const std::string &password) {
          fmt::print("Provisioned for the network '{}'\n", ssid);
        },
});
if (!provisioning.start()) {
  fmt::print("Failed to start provisioning\n");
  return;
}
fmt::print("Connect to '{}' and open http://{}\n", provisioning.get_ap_ssid(),
           provisioning.get_ip_address());

while (!provisioning.is_completed()) {
  std::this_thread::sleep_for(std::chrono::seconds(1));
}
// returns when the web server and the access point are down
provisioning.stop();
```

The page is not encrypted (HTTP), so only the password of the access point keeps
others from reading the credentials on their way. Without an `ap_password`, the
access point is open. `on_provisioned` is called
when the user clicks "Complete Setup" after a successful connection. It runs in
the task of the web server: do not call `stop()` from it. The web server
redirects unknown addresses to its page. For a captive portal, also run an
`espp::DnsServer` which answers every query with the IP address of the access
point, as the example does.

## Example

The [example](./example) demonstrates how to use the `espp::Provisioning`
class to configure WiFi credentials via a web interface, with support for
scanning networks, testing connections, and managing stored credentials.
