// The auto-connect query (no module) a hand-back carries so the hub opens the
// device the app just released, without a chooser.
function hubConnectQuery(identity) {
  const q = new URLSearchParams();
  if (!identity || (identity.transport !== "usb" && identity.transport !== "serial")) return "";
  q.set("autoconnect", "1");
  q.set("transport", identity.transport);
  if (identity.vid != null) q.set("vid", "0x" + identity.vid.toString(16).padStart(4, "0"));
  if (identity.pid != null) q.set("pid", "0x" + identity.pid.toString(16).padStart(4, "0"));
  if (identity.serial) q.set("serial", identity.serial);
  return q.toString();
}
// A plain left click on "Device Hub" while connected hands the device back.
// handover.connected() says whether the page holds a device;
// handover.handBack() closes it the way a manual Disconnect does (stop the
// supervisor, close, then post the released notice) and resolves the
// device's identity; the tab then navigates to the hub with the auto-connect
// query. The href stays the plain hub URL, so middle-click / open-in-new-tab
// / modified clicks keep working and never close anything. One hand-back at
// a time: a second click while the first is closing is swallowed (the guard
// is never cleared on success — the page navigates away — and cleared on
// failure). The chooser-less pick-up on the hub needs the same origin (the
// device grant is per origin); a console on another origin still lands on
// the hub with the identity in the URL, and the hub offers Connect.
function installAppHandBack(handover) {
  const hub = typeof document !== "undefined" ? document.getElementById("navHub") : null;
  if (!hub) return;
  let handingBack = false;
  hub.addEventListener("click", (ev) => {
    if (ev.defaultPrevented || ev.button !== 0 || ev.metaKey || ev.ctrlKey || ev.shiftKey || ev.altKey) return;
    if (handingBack) { ev.preventDefault(); return; }
    if (!handover.connected()) return;
    ev.preventDefault();
    handingBack = true;
    const target = hub.href;
    Promise.resolve().then(() => handover.handBack()).then(
      (identity) => { const q = hubConnectQuery(identity); location.assign(target + (q ? "?" + q : "")); },
      () => { handingBack = false; location.assign(target); });
  });
}
