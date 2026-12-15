#pragma once

// Inspection and configuration of the fake ESP-IDF I2C master driver
// (fake_idf/driver/i2c_master.h). Thread-safe.

#include <cstddef>
#include <functional>

namespace fake_i2c_master {
/// Number of buses created and not yet deleted.
size_t live_buses();
/// Number of devices attached (added and not yet removed), on every bus.
size_t live_devices();
/// Whether the port is claimed by a bus that was not deleted.
bool port_claimed(int port);
/// Number of calls given a bus or device handle that was deleted (or never
/// created): each one is a use-after-free on a target.
size_t invalid_handle_uses();
/// Model ESP-IDF 5.4.x, whose i2c_del_master_bus() does not check for
/// attached devices: it deletes the bus anyway, and a device left on it then
/// uses the deleted bus when it is removed. (Default: the >= 5.5 behavior,
/// which refuses with ESP_ERR_INVALID_STATE.)
void set_del_bus_checks_devices(bool checks);
/// Make the next count calls of i2c_master_bus_rm_device() fail with
/// ESP_ERR_INVALID_STATE, changing nothing (as ESP-IDF 5.4 does while the bus
/// is busy).
void fail_next_rm_device(size_t count);
/// Called by i2c_master_bus_rm_device() before it does anything (outside the
/// driver's lock), e.g. to hold a removal in progress.
void set_rm_device_hook(std::function<void()> hook);
/// Forget everything (between test cases).
void reset();
} // namespace fake_i2c_master
