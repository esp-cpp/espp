// Links may carry, besides ?module=, parameters that make a page connect on
// load WITHOUT the browser chooser to a device this origin was already
// granted (the Device Hub links its apps this way after releasing the
// device):  ?autoconnect=1&transport=usb|serial&vid=0x1209&pid=0x0d32&serial=ABC
// vid / pid are hex (0x..) or decimal; `serial` is the USB serial number
// (WebUSB only: Web Serial exposes vid / pid alone).
function parseConnectParams(search) {
  const q = new URLSearchParams(search || "");
  const num = (key) => {
    const raw = q.get(key);
    if (raw === null) return null;
    const s = raw.trim();
    if (!/^(0x[0-9a-f]+|[0-9]+)$/i.test(s)) return null;
    const v = Number(s);
    return Number.isInteger(v) && v >= 0 && v <= 0xFFFF ? v : null;
  };
  const transport = (q.get("transport") || "").trim().toLowerCase();
  const flag = (q.get("autoconnect") || "").trim().toLowerCase();
  return {
    autoconnect: flag === "1" || flag === "true" || flag === "yes",
    transport: transport === "usb" || transport === "serial" ? transport : null,
    vid: num("vid"),
    pid: num("pid"),
    serial: (q.get("serial") || "").trim() || null,
  };
}
// The identity of an open connection: enough to find the same device again
// (after a reboot it re-enumerates as a NEW USBDevice / SerialPort object
// with the same ids) and to build hand-off links.
function usbIdentity(device) {
  return { transport: "usb", vid: device.vendorId, pid: device.productId, serial: device.serialNumber || null };
}
function serialIdentity(port) {
  const info = port && typeof port.getInfo === "function" ? (port.getInfo() || {}) : {};
  return { transport: "serial", vid: info.usbVendorId != null ? info.usbVendorId : null,
           pid: info.usbProductId != null ? info.usbProductId : null, serial: null };
}
// Is `got` (the identity of a device that just appeared) the device `want`
// names? vid + pid must match; the serial number only when both sides
// report one (a serial-port arrival never has one). An arrival with no
// usable ids is never a match.
function identityMatches(want, got) {
  if (!want || !got || got.vid == null || got.pid == null) return false;
  if (want.vid != null && want.vid !== got.vid) return false;
  if (want.pid != null && want.pid !== got.pid) return false;
  if (want.serial && got.serial && want.serial !== got.serial) return false;
  return true;
}
function describeIdentity(identity) {
  if (!identity) return "device";
  const hex = (v) => v == null ? "?" : "0x" + v.toString(16).padStart(4, "0");
  return (identity.transport === "serial" ? "serial port" : "USB device") + " " + hex(identity.vid) + ":" + hex(identity.pid) +
         (identity.serial ? " sn " + identity.serial : "");
}
// Pick, among the devices this origin may already use (navigator.usb
// .getDevices() / navigator.serial.getPorts()), the one `want` names: vid
// and pid must match when given; a serial number must match when both sides
// report one (a device that reports none is accepted only when it is the
// sole candidate). Several candidates without a serial -> the first. With no
// ids at all only a lone permitted device is accepted.
function pickUsbDevice(devices, want) {
  const list = Array.isArray(devices) ? devices.filter(Boolean) : [];
  if (!want || (want.vid == null && want.pid == null && !want.serial)) return list.length === 1 ? list[0] : null;
  const byIds = list.filter(d => (want.vid == null || d.vendorId === want.vid) && (want.pid == null || d.productId === want.pid));
  if (want.serial) {
    const exact = byIds.find(d => d.serialNumber === want.serial);
    if (exact) return exact;
    const unnamed = byIds.filter(d => !d.serialNumber);
    return unnamed.length === 1 ? unnamed[0] : null;
  }
  return byIds.length ? byIds[0] : null;
}
function pickSerialPort(ports, want) {
  const list = Array.isArray(ports) ? ports.filter(Boolean) : [];
  if (!want || (want.vid == null && want.pid == null)) return list.length === 1 ? list[0] : null;
  const byIds = list.filter(p => { const id = serialIdentity(p); return (want.vid == null || id.vid === want.vid) && (want.pid == null || id.pid === want.pid); });
  return byIds.length ? byIds[0] : null;
}
async function findPermittedUsbDevice(want) {
  if (typeof navigator === "undefined" || !navigator.usb || typeof navigator.usb.getDevices !== "function") return null;
  try { return pickUsbDevice(await navigator.usb.getDevices(), want); } catch (_) { return null; }
}
async function findPermittedSerialPort(want) {
  if (typeof navigator === "undefined" || !navigator.serial || typeof navigator.serial.getPorts !== "function") return null;
  try { return pickSerialPort(await navigator.serial.getPorts(), want); } catch (_) { return null; }
}
// "Auto-reconnect" checkbox preference, shared by every app on this origin
// (localStorage; default on; access may throw in private windows).
const AUTO_RECONNECT_KEY = "espp.autoReconnect";
function loadAutoReconnect() {
  try { const v = localStorage.getItem(AUTO_RECONNECT_KEY); return v === null ? true : v === "1"; } catch (_) { return true; }
}
function saveAutoReconnect(on) { try { localStorage.setItem(AUTO_RECONNECT_KEY, on ? "1" : "0"); } catch (_) {} }
// One open at a time per page. Every connect entry point — the Connect
// button(s), the ?autoconnect path and the reconnect supervisor — runs
// through gate.run(fn); while an open is in progress a second entry is
// refused (resolves false) instead of racing the first: the later
// completion would otherwise overwrite a live transport without closing it
// or orphan a claimed USB device. The supervisor consults isBusy() and
// waits rather than counting a refused entry as a failed attempt.
// opts.connected() is the page's "already holds a device" predicate: the
// gate serializes opens but does not know about an adopted connection, so
// run() also refuses (opens nothing) while the page is connected — a
// reconnect callback whose permitted-device lookup outlived a manual
// connect must not open the same device a second time.
function createOpenGate(opts) {
  const connected = opts && typeof opts.connected === "function" ? opts.connected : () => false;
  const gate = { busy: false };
  gate.isBusy = () => gate.busy;
  gate.isConnected = () => !!connected();
  gate.run = async (fn) => {
    if (gate.busy || connected()) return false;
    gate.busy = true;
    try { return await fn(); } finally { gate.busy = false; }
  };
  return gate;
}
// Reconnect supervisor. After an UNEXPECTED link loss (unplug, reboot) it
// retries opts.reconnect(identity, attempt) -> bool on a bounded back-off
// until an attempt succeeds, the attempts run out, or stop() is called; a
// platform `connect` event (onDeviceAppeared) retries at once. opts.enabled()
// (the checkbox) is consulted on every attempt. expectReboot() marks a
// reboot the page itself requested (longer window, friendlier log);
// suppress() cancels reconnecting until the next successful connect (a
// bootloader reboot: the device comes back as a DIFFERENT USB device that
// this page cannot drive). opts.log(cls, text) receives progress lines.
// Attempts never overlap: one opts.reconnect() call is in flight at a time
// (two concurrent opens of the same device would race each other); an
// arrival event during an attempt is remembered and retried right after
// the current attempt settles. A loss that happens while an older attempt
// is still in flight (the device dropped again during the post-open
// discovery probe) starts a new generation; when the stale attempt settles
// it hands over by scheduling the current generation's pending retry.
// opts.gate (createOpenGate) is shared with the page's manual / auto-connect
// paths: while one of those holds it the supervisor polls instead of opening.
// Cancellation: stop() (the checkbox unticked, a manual disconnect) and a
// newer loss cancel the attempt in flight. opts.reconnect(identity, n,
// token) may consult token.cancelled(); when a cancelled attempt settles
// the supervisor ignores the page's connected() call made while it was
// open and runs opts.discard() (the page's close path), so an open that
// finished after the user said "stop" is closed instead of adopted.
function createReconnectSupervisor(opts) {
  const delays = opts.delaysMs || [500, 1000, 1500, 2000, 3000, 4000, 5000, 5000, 5000, 5000];
  const rebootDelays = opts.rebootDelaysMs || delays.concat([5000, 5000, 5000, 5000, 5000, 5000]);
  const log = typeof opts.log === "function" ? opts.log : () => {};
  // generations <= cancelBefore are cancelled; inFlightGen is the generation of the attempt in flight
  const sup = { active: false, identity: null, attempt: 0, expected: false, suppressed: false, timer: null, generation: 0, inFlight: false, retryAfter: false, cancelBefore: 0, inFlightGen: 0 };
  const cancelled = (gen) => gen <= sup.cancelBefore;
  const cancelCurrent = () => { sup.cancelBefore = sup.generation; };
  const clearTimer = () => { if (sup.timer) { clearTimeout(sup.timer); sup.timer = null; } };
  const schedule = (gen, ms) => { clearTimer(); sup.timer = setTimeout(() => { sup.timer = null; attempt(gen); }, ms); };
  async function attempt(gen) {
    if (gen !== sup.generation || !sup.active) return;
    if (sup.inFlight) { sup.retryAfter = true; return; } // serialized: retry once the current attempt settles
    if (opts.gate && opts.gate.isBusy()) { schedule(gen, 250); return; } // a manual / auto-connect open is in progress: wait, not an attempt
    if (!opts.enabled()) { sup.stop("auto-reconnect is off"); return; }
    const plan = sup.expected ? rebootDelays : delays;
    sup.attempt++;
    let ok = false;
    sup.inFlight = true; sup.inFlightGen = gen; sup.retryAfter = false;
    const token = { cancelled: () => cancelled(gen) };
    try { ok = await opts.reconnect(sup.identity, sup.attempt, token); }
    catch (e) { if (!cancelled(gen)) log("warn", "reconnect attempt " + sup.attempt + " failed: " + (e && e.message ? e.message : e)); }
    finally { sup.inFlight = false; }
    if (cancelled(gen) && ok) {
      // stop() / a newer loss happened while the open was pending and the
      // open succeeded anyway: it must not stay adopted (the page's
      // connected() was ignored). An attempt that opened nothing (lookup
      // failed, returned false) has nothing to discard; running the page's
      // disconnect then would drop a manual connection made meanwhile.
      if (typeof opts.discard === "function") { try { await opts.discard(); } catch (_) {} }
    }
    if (gen !== sup.generation) {
      // stale: a newer loss owns the supervisor now. Its timer may already
      // have fired into our in-flight attempt (retryAfter) and left no timer
      // behind, so re-arm it here or auto-reconnect would stall for good.
      const pending = sup.retryAfter; sup.retryAfter = false;
      if (sup.active && !sup.timer && pending) schedule(sup.generation, 100);
      return;
    }
    if (!sup.active) { sup.retryAfter = false; return; }
    if (ok) { sup.active = false; sup.expected = false; sup.retryAfter = false; clearTimer(); return; }
    if (sup.attempt >= plan.length) { sup.stop("gave up reconnecting after " + sup.attempt + " attempts; use Connect"); return; }
    if (sup.retryAfter) { sup.retryAfter = false; schedule(gen, 100); return; } // the device showed up meanwhile
    schedule(gen, plan[sup.attempt]);
  }
  // the page lost its connection without asking for it
  sup.onLinkLost = (identity) => {
    clearTimer();
    cancelCurrent();
    sup.generation++;
    if (sup.suppressed) { sup.suppressed = false; sup.active = false; log("sys", "Not reconnecting: the device was asked to reboot into its bootloader (it enumerates as a different USB device; use Connect once it is back in the application)."); return; }
    if (!opts.enabled() || !identity) { sup.active = false; return; }
    sup.active = true; sup.identity = identity; sup.attempt = 0;
    const plan = sup.expected ? rebootDelays : delays;
    log("sys", (sup.expected ? "Device is rebooting — reconnecting to " : "Link lost — trying to reconnect to ") + describeIdentity(identity) + " (auto-reconnect; uncheck to stop)…");
    schedule(sup.generation, plan[0]);
  };
  // a permitted device re-appeared (navigator.usb / navigator.serial
  // "connect"): only the device being recovered wakes the supervisor — an
  // unrelated arrival would otherwise burn one of the bounded retries
  sup.onDeviceAppeared = (identity) => {
    if (!sup.active || !identityMatches(sup.identity, identity)) return;
    if (sup.inFlight) sup.retryAfter = true; else schedule(sup.generation, 100);
  };
  sup.expectReboot = () => { sup.expected = true; sup.suppressed = false; };
  sup.suppress = () => { sup.suppressed = true; sup.expected = false; };
  // a connection was established (manually or by a successful attempt)
  sup.connected = () => {
    if (sup.inFlight && cancelled(sup.inFlightGen)) return; // a cancelled attempt's open: it is about to be discarded
    clearTimer(); sup.generation++; sup.active = false; sup.expected = false; sup.suppressed = false; sup.attempt = 0; sup.retryAfter = false; };
  sup.stop = (reason) => { clearTimer(); cancelCurrent(); sup.generation++; const was = sup.active; sup.active = false; sup.expected = false; sup.retryAfter = false; if (was && reason) log("sys", "Auto-reconnect stopped: " + reason + "."); };
  sup.isActive = () => sup.active;
  return sup;
}
// Forward the platform "a permitted device was (re)attached" events to the
// supervisor, with the arriving device's identity, so a reboot is caught
// the moment the device enumerates (and other devices are ignored).
function watchDeviceArrivals(sup) {
  if (typeof navigator === "undefined") return;
  if (navigator.usb && typeof navigator.usb.addEventListener === "function")
    navigator.usb.addEventListener("connect", (ev) => sup.onDeviceAppeared(ev && ev.device ? usbIdentity(ev.device) : null));
  if (navigator.serial && typeof navigator.serial.addEventListener === "function")
    navigator.serial.addEventListener("connect", (ev) => { const port = ev && (ev.port || ev.target); sup.onDeviceAppeared(port ? serialIdentity(port) : null); });
}
// App -> hub notice that an app released its device (manual disconnect or
// page closed), so a hub that handed the device off can offer to reconnect.
// Same-origin pages only (BroadcastChannel); best effort everywhere.
function openDeviceChannel() {
  let channel = null;
  try { channel = typeof BroadcastChannel === "function" ? new BroadcastChannel("espp-device") : null; } catch (_) { return null; }
  // Close the channel when the page goes away (no late deliveries to a page
  // that is unloading, no leaked channel across rapid reloads). The listener
  // is registered on a later task so it runs AFTER the page's own pagehide
  // handler, which still needs the channel to post its released notice.
  if (channel && typeof window !== "undefined" && typeof window.addEventListener === "function")
    setTimeout(() => window.addEventListener("pagehide", () => { try { channel.close(); } catch (_) {} }, { once: true }), 0);
  return channel;
}
function postReleased(channel, identity) {
  if (!channel || !identity) return;
  try { channel.postMessage({ type: "released", identity: identity, page: (typeof location !== "undefined" ? location.pathname : "").split("/").pop() }); } catch (_) {}
}
