// A virtual device: the device-side C++ of an espp example compiled to
// WebAssembly (e.g. the CAN bridge with its simulated DS402 node,
// components/canopen/can_bridge_example/virtual), behind the same transport
// interface as the pages' UsbTransport / SerialTransport -- open(), send(bytes),
// readLoop(onData), close(), describe(), identity() -- so a page talks to it
// exactly as to hardware, byte stream and all.
//
// The module is an optional script next to the page (built by the example's
// build_wasm.sh; the docs build publishes it with the apps): a page offers the
// virtual device only if loadVirtualDevice() found it. Time runs on a timer:
// every `tickMs` the device advances by the real time elapsed, at most
// VIRTUAL_MAX_TICK_MS per step: a backgrounded tab's pause is skipped, not
// replayed.
//
// spec: { script: "virtual_can_bridge.js", factory: "VirtualCanBridgeModule",
//         prefix: "vcb", name: "Virtual CAN bridge", args: [1], tickMs: 10 }
// The module exports <prefix>_create(...args), _destroy, _alloc, _free, _feed,
// _tick, _output, _output_size (and may export more, e.g. vcb_set_node_connected,
// reached through call()).
const VIRTUAL_MAX_TICK_MS = 250;
function loadVirtualDevice(spec) {
  if (typeof globalThis !== "undefined" && typeof globalThis[spec.factory] === "function")
    return Promise.resolve(true);
  if (typeof document === "undefined") return Promise.resolve(false);
  return new Promise((resolve) => {
    const s = document.createElement("script");
    s.src = spec.script;
    s.onload = () => resolve(typeof globalThis[spec.factory] === "function");
    s.onerror = () => { s.remove(); resolve(false); };
    document.head.appendChild(s);
  });
}
class VirtualDeviceTransport {
  constructor(spec) {
    this.spec = spec; this.M = null; this.handle = 0; this.onData = null;
    this.timer = null; this.last = 0; this.closed = null; this.finish = null;
  }
  fn(name) { return this.M["_" + this.spec.prefix + "_" + name]; }
  async open() {
    const factory = globalThis[this.spec.factory];
    if (typeof factory !== "function") throw new Error(this.spec.name + " is not available (" + this.spec.script + " not loaded)");
    this.M = await factory();
    this.handle = this.fn("create")(...(this.spec.args || []));
    if (!this.handle) throw new Error(this.spec.name + ": create failed");
    this.closed = new Promise((resolve) => { this.finish = resolve; });
    const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());
    this.last = now();
    this.timer = setInterval(() => {
      if (!this.handle) return;
      // the clock follows real time; one step is capped, so after a pause (a
      // suspended tab) the device moves on without replaying the gap
      const elapsed = Math.floor(now() - this.last);
      if (elapsed <= 0) return;
      this.last += elapsed;
      this.fn("tick")(this.handle, Math.min(VIRTUAL_MAX_TICK_MS, elapsed));
      this.deliver();
    }, this.spec.tickMs || 10);
  }
  describe() { return this.spec.name + " [virtual device, WebAssembly]"; }
  identity() { return null; } // nothing to find again after a reboot, nothing to hand off
  // Call another export on the device, e.g. call("set_node_connected", 0).
  call(name, ...args) { return this.handle ? this.fn(name)(this.handle, ...args) : undefined; }
  async send(bytes) {
    if (!this.handle) throw new Error("virtual device closed");
    const p = this.fn("alloc")(bytes.length);
    this.M.HEAPU8.set(bytes, p);
    this.fn("feed")(this.handle, p, bytes.length);
    this.fn("free")(p);
    // answers arrive asynchronously, like from hardware
    setTimeout(() => this.deliver(), 0);
  }
  deliver() {
    if (!this.handle || !this.onData) return; // kept queued until readLoop() attaches
    const p = this.fn("output")(this.handle);
    const n = this.fn("output_size")(this.handle);
    if (n > 0) this.onData(this.M.HEAPU8.slice(p, p + n));
  }
  async readLoop(onData) { this.onData = onData; return this.closed; }
  async close() {
    if (this.timer) { clearInterval(this.timer); this.timer = null; }
    if (this.handle) { this.fn("destroy")(this.handle); this.handle = 0; }
    this.onData = null;
    if (this.finish) { this.finish(); this.finish = null; }
  }
}
