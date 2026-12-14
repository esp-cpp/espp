// Host implementation of the fake ESP-IDF I2C master driver: see
// fake_idf/driver/i2c_master.h.

#include <map>
#include <set>

extern "C" {
#include <driver/i2c_master.h>
}

#include "fake_i2c_master_state.hpp"

struct i2c_master_bus_t {
  int port;
  std::set<i2c_master_dev_handle_t> devices;
};

struct i2c_master_dev_t {
  i2c_master_bus_handle_t bus;
  uint16_t address;
};

namespace {
std::set<i2c_master_bus_handle_t> g_buses;
std::set<i2c_master_dev_handle_t> g_devices;
std::map<int, i2c_master_bus_handle_t> g_ports;
size_t g_invalid_uses = 0;

bool valid(i2c_master_bus_handle_t bus) {
  if (g_buses.count(bus) == 0) {
    g_invalid_uses++;
    return false;
  }
  return true;
}

bool valid(i2c_master_dev_handle_t dev) {
  if (g_devices.count(dev) == 0) {
    g_invalid_uses++;
    return false;
  }
  return true;
}
} // namespace

namespace fake_i2c_master {
size_t live_buses() { return g_buses.size(); }
size_t live_devices() { return g_devices.size(); }
bool port_claimed(int port) { return g_ports.count(port) != 0; }
size_t invalid_handle_uses() { return g_invalid_uses; }
void reset() {
  for (auto *dev : g_devices) {
    delete dev;
  }
  for (auto *bus : g_buses) {
    delete bus;
  }
  g_devices.clear();
  g_buses.clear();
  g_ports.clear();
  g_invalid_uses = 0;
}
} // namespace fake_i2c_master

extern "C" {
const char *esp_err_to_name(esp_err_t code) {
  switch (code) {
  case ESP_OK:
    return "ESP_OK";
  case ESP_ERR_INVALID_ARG:
    return "ESP_ERR_INVALID_ARG";
  case ESP_ERR_INVALID_STATE:
    return "ESP_ERR_INVALID_STATE";
  case ESP_ERR_NOT_FOUND:
    return "ESP_ERR_NOT_FOUND";
  default:
    return "ESP_FAIL";
  }
}

esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t *bus_config,
                             i2c_master_bus_handle_t *ret_bus_handle) {
  if (bus_config == nullptr || ret_bus_handle == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  if (g_ports.count(bus_config->i2c_port) != 0) {
    return ESP_ERR_NOT_FOUND; // (ESP-IDF: "acquire bus failed")
  }
  auto *bus = new i2c_master_bus_t{bus_config->i2c_port, {}};
  g_buses.insert(bus);
  g_ports[bus->port] = bus;
  *ret_bus_handle = bus;
  return ESP_OK;
}

esp_err_t i2c_del_master_bus(i2c_master_bus_handle_t bus_handle) {
  if (!valid(bus_handle)) {
    return ESP_ERR_INVALID_ARG;
  }
  if (!bus_handle->devices.empty()) {
    return ESP_ERR_INVALID_STATE; // devices are still attached
  }
  g_ports.erase(bus_handle->port);
  g_buses.erase(bus_handle);
  delete bus_handle;
  return ESP_OK;
}

esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t bus_handle,
                                    const i2c_device_config_t *dev_config,
                                    i2c_master_dev_handle_t *ret_handle) {
  if (!valid(bus_handle) || dev_config == nullptr || ret_handle == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  auto *dev = new i2c_master_dev_t{bus_handle, dev_config->device_address};
  g_devices.insert(dev);
  bus_handle->devices.insert(dev);
  *ret_handle = dev;
  return ESP_OK;
}

esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t handle) {
  if (!valid(handle) || !valid(handle->bus)) {
    return ESP_ERR_INVALID_ARG;
  }
  handle->bus->devices.erase(handle);
  g_devices.erase(handle);
  delete handle;
  return ESP_OK;
}

esp_err_t i2c_master_probe(i2c_master_bus_handle_t bus_handle, uint16_t, int) {
  return valid(bus_handle) ? ESP_OK : ESP_ERR_INVALID_ARG;
}

esp_err_t i2c_master_transmit(i2c_master_dev_handle_t i2c_dev, const uint8_t *, size_t, int) {
  return valid(i2c_dev) ? ESP_OK : ESP_ERR_INVALID_ARG;
}

esp_err_t i2c_master_receive(i2c_master_dev_handle_t i2c_dev, uint8_t *, size_t, int) {
  return valid(i2c_dev) ? ESP_OK : ESP_ERR_INVALID_ARG;
}

esp_err_t i2c_master_transmit_receive(i2c_master_dev_handle_t i2c_dev, const uint8_t *, size_t,
                                      uint8_t *, size_t, int) {
  return valid(i2c_dev) ? ESP_OK : ESP_ERR_INVALID_ARG;
}
} // extern "C"
