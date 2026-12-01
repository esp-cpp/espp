// WebAssembly entry points of the virtual CAN bridge (virtual_can_bridge.hpp),
// for the web apps' "virtual device" transport (web/shared/virtual_device.js).
// Built by build_wasm.sh. Plain C functions on a handle; the page copies bytes
// in through vcb_alloc'd memory and reads the device's output in place.

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <span>
#include <vector>

#include "virtual_can_bridge.hpp"

namespace {
struct Instance {
  can_bridge::VirtualCanBridge device;
  std::vector<uint8_t> output; // what vcb_output() points at, until the next call
};
} // namespace

extern "C" {

/// A new virtual bridge whose simulated DS402 node has `node_id` (1..127).
Instance *vcb_create(int node_id) {
  if (node_id < 1 || node_id > 127)
    return nullptr;
  return new Instance{can_bridge::VirtualCanBridge({.node_id = static_cast<uint8_t>(node_id)}), {}};
}

void vcb_destroy(Instance *vcb) { delete vcb; }

uint8_t *vcb_alloc(int size) { return static_cast<uint8_t *>(std::malloc(size > 0 ? size : 1)); }
void vcb_free(uint8_t *p) { std::free(p); }

/// Bytes from the host; the device's answers are queued for vcb_output().
void vcb_feed(Instance *vcb, const uint8_t *data, int size) {
  if (vcb && data && size > 0)
    vcb->device.feed(std::span<const uint8_t>(data, static_cast<size_t>(size)));
}

/// Advance simulated time by `ms` milliseconds.
void vcb_tick(Instance *vcb, int ms) {
  if (vcb && ms >= 0)
    vcb->device.tick(std::chrono::milliseconds(ms));
}

/// Take what the device sent since the last call: returns a pointer to it
/// (valid until the next vcb_output / vcb_destroy) and its size via vcb_output_size().
const uint8_t *vcb_output(Instance *vcb) {
  if (!vcb)
    return nullptr;
  vcb->output = vcb->device.take_output();
  return vcb->output.data();
}
int vcb_output_size(Instance *vcb) { return vcb ? static_cast<int>(vcb->output.size()) : 0; }

/// Plug the simulated node in (1) or out (0).
void vcb_set_node_connected(Instance *vcb, int connected) {
  if (vcb)
    vcb->device.set_node_connected(connected != 0);
}
int vcb_node_connected(Instance *vcb) { return vcb && vcb->device.node_connected() ? 1 : 0; }

} // extern "C"
