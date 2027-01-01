# NVS (Non-Volatile Storage) Component

[![Badge](https://components.espressif.com/components/espp/nvs/badge.svg)](https://components.espressif.com/components/espp/nvs)

The `nvs` component provides various utility classes for interfacing with the
ESP `nvs` subsystem to store and retrieve data that persists between power
cycles and power loss. NVS keeps values under a key, and keys in a namespace.
Both names can have up to 15 characters.

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [NVS (Non-Volatile Storage) Component](#nvs-non-volatile-storage-component)
  - [NVS](#nvs)
  - [NVS Handle](#nvs-handle)
  - [Features](#features)
  - [Usage](#usage)
  - [Example](#example)

<!-- markdown-toc end -->

## NVS

The `espp::Nvs` class represents an NVS controller. It initializes and erases
the NVS partition, and reads or writes single values, where each call gives the
namespace and the key. Each write is committed at once.

## NVS Handle

The `espp::NvsHandle` class manages individual NVS storage handles, allowing for
scoped control over specific NVS namespaces. It simplifies operations like
reading, writing, and committing key-value pairs within these namespaces.

## Features

- `Nvs::init()` initializes the partition. If that fails because there are no
  free pages or a new version was found, it erases the partition and tries
  again.
- `Nvs::get_var()`, `Nvs::set_var()` and `Nvs::get_or_set_var()`, which stores a
  default if the key does not exist.
- `Nvs::erase()` erases a key, a namespace or the whole partition.
- `NvsHandle::get()` and `NvsHandle::set()` work on one open namespace.
  `NvsHandle::commit()` saves what was set.
- Values can be integers, `bool`, `float`, `std::string`, or a
  `std::vector<uint8_t>` for any other data.
- Errors are returned in a `std::error_code`, with a text in `message()`.

## Usage

```cpp
#include <string>
#include <system_error>

#include "format.hpp"
#include "nvs.hpp"

std::error_code ec;
espp::Nvs nvs;
nvs.init(ec);

// read a value, or store the default if it is not there yet
uint8_t counter = 0;
nvs.get_or_set_var("system", "reset_counter", counter, counter, ec);
if (ec) {
  fmt::print("could not read the counter: {}\n", ec.message());
  return;
}
fmt::print("reset counter: {}\n", counter);
counter++;
nvs.set_var("system", "reset_counter", counter, ec);
if (ec) {
  fmt::print("could not save the counter: {}\n", ec.message());
  return;
}

// several values in one namespace: one handle, one commit
espp::NvsHandle settings = nvs.get_handle("settings", ec);
settings.set("name", std::string("espp"), ec);
settings.set("gain", 1.5f, ec);
settings.commit(ec);
if (ec) {
  fmt::print("could not save: {}\n", ec.message());
  ec.clear();
}

std::string name;
settings.get("name", name, ec);
fmt::print("name: '{}'\n", name);
```

The functions set `ec` when they fail, but do not clear it when they succeed,
and the ones of `Nvs` that take a namespace do nothing if it is set already. So
clear it after an error. A value that was set through a handle is only sure to
be stored after `commit()`.

## Example

The [example](./example) shows the use of the `NVS` component to save a variable
to the NVS and load it after reset.
