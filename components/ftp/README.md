# FTP (File Transfer Protocol) Component

[![Badge](https://components.espressif.com/components/espp/ftp/badge.svg)](https://components.espressif.com/components/espp/ftp)

The `ftp` component provides an implementation of various parts of the file
transfer protocol. With its server, a computer in the same network can read and
write the files on your device with a normal FTP program. It uses the `socket`,
`task` and `file_system` components.

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [FTP (File Transfer Protocol) Component](#ftp-file-transfer-protocol-component)
  - [Features](#features)
  - [FTP Server](#ftp-server)
  - [FTP Client](#ftp-client)
  - [Usage](#usage)
  - [Example](#example)

<!-- markdown-toc end -->

## Features

- Several clients at the same time, each in a task of its own
- Upload (`STOR`), download (`RETR`) and delete (`DELE`) files
- List (`LIST`), create (`MKD`), change (`CWD`, `CDUP`) and remove (`RMD`)
  directories
- Rename files and directories (`RNFR`, `RNTO`), get the size of a file (`SIZE`)
- Active (`PORT`) and passive (`PASV`) data connections
- Files are sent and received in blocks of 1024 bytes, so they do not have to
  fit into memory.

## FTP Server

The `FtpServer` class implements a simple FTP server. It accepts new connections
and spawns a new `FtpClientSession` for each one. Each session is handled in its
own thread.

There can be 10 clients at the most, and on a chip fewer. There the limit
depends on the sockets (`CONFIG_LWIP_MAX_SOCKETS`, whose default of 10 is enough
for 4 clients) and on the memory: 26 KB have to be free when the first client
connects, and 16 KB more for each one that is connected already. A connected
client takes about 10 KB itself, and up to 16 KB more while it transfers
something. So there is room for 2 with 60 KB free before the first one, and for 4
with 110 KB, if the others are idle when one connects. Any other client gets the
response `421`.

The `FtpClientSession` class implements the FTP protocol. It is responsible for
handling the commands and sending the responses.

Note that the FTP server does not implement any authentication mechanism. It
accepts any username and password. The connection is not encrypted. Clients
can reach what is in the root directory you give it, and nothing else. (On a
computer, symbolic links in it are followed. Clients cannot make any.) They see
its real path, for example `/littlefs`. For more than one file system, make a
server for each, with a port of its own.

## FTP Client

The FTP client is not implemented yet. `ftp_client.hpp` has the class
`FtpClient`, but functions such as `connect()` and `download_file()` are only
declared, so a program which calls them does not link.

## Usage

```cpp
#include <atomic>
#include <chrono>
#include <thread>

#include "file_system.hpp"
#include "ftp_server.hpp"
#include "wifi_sta.hpp"

std::string ip_address;
std::atomic<bool> got_ip{false};
espp::WifiSta wifi_sta({
    .ssid = "myssid",
    .password = "mypassword",
    .num_connect_retries = 5,
    .on_got_ip =
        [&](ip_event_got_ip_t *eventdata) {
          if (got_ip) {
            return; // connected again: the server may be using the address
          }
          ip_address = fmt::format("{}.{}.{}.{}", IP2STR(&eventdata->ip_info.ip));
          got_ip = true;
        },
});
while (!got_ip) {
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
}

auto root = espp::FileSystem::get().get_root_path(); // get() mounts the file system
espp::FtpServer ftp_server(ip_address, 21, root);
if (!ftp_server.start()) {
  fmt::print("Failed to start the FTP server\n");
  return;
}

// the server runs in its own tasks, as long as the object lives
while (true) {
  std::this_thread::sleep_for(std::chrono::seconds(1));
}
```

The IP address is the one which the server tells its clients for passive
connections; it listens on all network interfaces.

The partition table of your project needs a partition for the file system, with
the label which is set in menuconfig (`littlefs` by default), or
`FileSystem::get()` aborts. The
[partitions.csv](./example/partitions.csv) of the example has one.

## Example

The [example](./example) showcases the use of the `FtpServer` from the `ftp`
component.
