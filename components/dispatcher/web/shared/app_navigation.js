// Links back to the Device Hub (primary) and the apps page. The static hrefs
// in the HTML are the hosted copies (always valid, also when this script
// never runs — a file:// page whose ES-module import is blocked). In the
// hosted apps directory (…/apps/ on the documentation site, or a local
// server in docs/apps) hub and apps page are siblings of every app, so the
// links are rewritten to the sibling files there; anywhere else — file://,
// a source tree served from http://localhost (where the haptics console is
// example/webapp/index.html itself) — they stay on the hosted copies.
const ESPP_APPS_BASE = "https://esp-cpp.github.io/espp/apps/";
function inHostedAppsDir(loc) {
  if (!loc || !/^https?:$/.test(loc.protocol)) return false;
  const dir = String(loc.pathname || "").replace(/[^/]*$/, "");
  return /\/apps\/$/.test(dir);
}
function navHref(file) {
  return inHostedAppsDir(typeof location !== "undefined" ? location : null) ? file : ESPP_APPS_BASE + file;
}
// Wire the #navHub / #navApps hrefs (every app). Returns the hub link.
function installAppNav() {
  const hub = typeof document !== "undefined" ? document.getElementById("navHub") : null;
  const apps = typeof document !== "undefined" ? document.getElementById("navApps") : null;
  if (apps) apps.href = navHref("index.html");
  if (hub) hub.href = navHref("dispatcher_hub.html");
  return hub;
}
