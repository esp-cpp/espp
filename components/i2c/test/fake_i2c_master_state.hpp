#pragma once

// Inspection of the fake ESP-IDF I2C master driver (fake_idf/driver/i2c_master.h).

#include <cstddef>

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
/// Forget everything (between test cases).
void reset();
} // namespace fake_i2c_master
