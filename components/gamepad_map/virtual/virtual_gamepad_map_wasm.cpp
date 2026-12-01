// WebAssembly entry points of the virtual gamepad map device
// (virtual_gamepad_map.hpp), for the Gamepad Map console's "virtual device"
// transport (dispatcher/web/shared/virtual_device.js). Built by build_wasm.sh.
// Plain C functions on a handle; the page copies bytes in through vgm_alloc'd
// memory and reads the device's output in place. The profile store lives in
// the module's in-memory file system: it lasts until the page is reloaded.

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <optional>
#include <span>
#include <vector>

#include "virtual_gamepad_map.hpp"

namespace {
struct Instance {
  espp::VirtualGamepadMap device{{.profiles_file = "/gamepad_profiles.bin"}};
  std::vector<uint8_t> output; // what vgm_output() points at, until the next call
};
} // namespace

extern "C" {

Instance *vgm_create() { return new Instance(); }
void vgm_destroy(Instance *vgm) { delete vgm; }

uint8_t *vgm_alloc(int size) { return static_cast<uint8_t *>(std::malloc(size > 0 ? size : 1)); }
void vgm_free(uint8_t *p) { std::free(p); }

/// Bytes from the host; the replies are queued for vgm_output().
void vgm_feed(Instance *vgm, const uint8_t *data, int size) {
  if (vgm && data && size > 0)
    vgm->device.feed(std::span<const uint8_t>(data, static_cast<size_t>(size)));
}

/// Advance the virtual controller by `ms` milliseconds (and send the stream's due events).
void vgm_tick(Instance *vgm, int ms) {
  if (vgm && ms >= 0)
    vgm->device.tick(std::chrono::milliseconds(ms));
}

/// Take what the device sent since the last call (valid until the next
/// vgm_output / vgm_destroy); its size via vgm_output_size().
const uint8_t *vgm_output(Instance *vgm) {
  if (!vgm)
    return nullptr;
  vgm->output = vgm->device.take_output();
  return vgm->output.data();
}
int vgm_output_size(Instance *vgm) { return vgm ? static_cast<int>(vgm->output.size()) : 0; }

/// Press (1) / release (0) button `button` (espp::GamepadState::Button).
void vgm_set_button(Instance *vgm, int button, int pressed) {
  if (vgm && button >= 0 && button < static_cast<int>(espp::GamepadState::BUTTON_COUNT))
    vgm->device.set_button(static_cast<espp::GamepadState::Button>(button), pressed != 0);
}

/// Hold axis `axis` (espp::GamepadState::Axis) at `value` (hold 1), or give it
/// back to the demo motion (hold 0).
void vgm_set_axis(Instance *vgm, int axis, int value, int hold) {
  if (vgm && axis >= 0 && axis < static_cast<int>(espp::GamepadState::AXIS_COUNT))
    vgm->device.set_axis(static_cast<espp::GamepadState::Axis>(axis),
                         hold ? std::optional<int32_t>(value) : std::nullopt);
}

/// How many TEST_RUMBLE requests the device has played.
int vgm_rumble_tests(Instance *vgm) { return vgm ? vgm->device.rumble_tests() : 0; }

} // extern "C"
