# File System Component

[![Badge](https://components.espressif.com/components/espp/file_system/badge.svg)](https://components.espressif.com/components/espp/file_system)

The `FileSystem` class provides a simple interface for interacting with the
filesystem. It provides a singleton class which manages the filesystem and also
includes the relevant POSIX, newlib, and C++ standard library headers providing
access to the filesystem. It is a wrapper around the `LittleFS` library and
can be configured using menuconfig to use a custom partition label.

It also provides some utility functions for interacting with the filesystem
and performing operations such as getting the total, used, and free space on
the filesystem, and listing files in a directory.

## Features

- `FileSystem::get()` returns the one instance, and mounts the partition when it
  is called for the first time.
- `get_mount_point()` and `get_root_path()` return where the files are: `/` and
  the label of the partition.
- `get_total_space()`, `get_used_space()` and `get_free_space()` in bytes, and
  `human_readable()` to print such a number.
- `get_files_in_path()` returns the files in a directory, also with its
  subdirectories.
- `list_directory()` returns a listing as text. A `ListConfig` selects the
  columns.
- `remove()` removes a file or a directory with everything in it,
  `remove_contents()` only what is in a directory.
- `set_mount_as_read_only()` and `set_grow_on_mount()`, which have to be called
  before the first `get()`.

## Usage

```cpp
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>

#include "file_system.hpp"
#include "logger.hpp"

espp::Logger logger({.tag = "files", .level = espp::Logger::Verbosity::INFO});
auto &fs = espp::FileSystem::get();
logger.info("{} of {} are free", fs.human_readable(fs.get_free_space()),
            fs.human_readable(fs.get_total_space()));

std::error_code ec;
const std::filesystem::path sandbox = fs.get_root_path() / "sandbox";
if (!std::filesystem::create_directory(sandbox, ec)) {
  logger.error("{} could not be created, or is there already", sandbox.string());
  return;
}
{
  std::ofstream ofs(sandbox / "hello.txt");
  ofs << "Hello World!";
}
std::string text;
{
  std::ifstream ifs(sandbox / "hello.txt");
  std::getline(ifs, text);
}
logger.info("read '{}'", text);

// all files and directories, also in subdirectories
for (const auto &file : fs.get_files_in_path(fs.get_root_path(), true, true)) {
  logger.info("  {}", file.string());
}
if (!fs.remove(sandbox, ec)) {
  logger.error("could not remove {}: {}", sandbox.string(), ec.message());
}
```

The partition table of the project needs a partition with the label that is set
in menuconfig, `littlefs` by default. Without it, `get()` aborts the program. A
partition that cannot be mounted is formatted. `chdir()` does not work with
LittleFS, so paths have to be absolute.

## Example

The [example](./example) shows how the `file_system` component can be used to
manage files on a [littlefs](https://github.com/littlefs-project/littlefs) file
system (wrapping the associated [esp_littlefs
component](https://github.com/joltwallet/esp_littlefs)).
