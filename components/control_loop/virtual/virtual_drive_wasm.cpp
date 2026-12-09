// WebAssembly entry points of the virtual Control Lab device
// (virtual_drive.hpp), for the Drive Lab web app's "virtual device"
// transport (dispatcher/web/shared/virtual_device.js). Built by build_wasm.sh.
// Plain C functions on a handle; the page copies bytes in through vd_alloc'd
// memory and reads the device's output in place.

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <span>
#include <vector>

#include "virtual_drive.hpp"

namespace {
struct Instance {
  espp::VirtualDrive device{{}};
  std::vector<uint8_t> output; // what vd_output() points at, until the next call
};
} // namespace

extern "C" {

Instance *vd_create() { return new Instance(); }
void vd_destroy(Instance *vcl) { delete vcl; }

uint8_t *vd_alloc(int size) { return static_cast<uint8_t *>(std::malloc(size > 0 ? size : 1)); }
void vd_free(uint8_t *p) { std::free(p); }

/// Bytes from the host; the replies are queued for vd_output().
void vd_feed(Instance *vcl, const uint8_t *data, int size) {
  if (vcl && data && size > 0)
    vcl->device.feed(std::span<const uint8_t>(data, static_cast<size_t>(size)));
}

/// Advance the simulation by `ms` milliseconds (and stream the samples that are due).
void vd_tick(Instance *vcl, int ms) {
  if (vcl && ms >= 0)
    vcl->device.tick(std::chrono::milliseconds(ms));
}

/// Take what the device sent since the last call (valid until the next
/// vd_output / vd_destroy); its size via vd_output_size().
const uint8_t *vd_output(Instance *vcl) {
  if (!vcl)
    return nullptr;
  vcl->output = vcl->device.take_output();
  return vcl->output.data();
}
int vd_output_size(Instance *vcl) { return vcl ? static_cast<int>(vcl->output.size()) : 0; }

} // extern "C"
