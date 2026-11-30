function parseDiscovery(payload) {
  let i = 0;
  const need = (n) => { if (i + n > payload.length) throw new Error("truncated discovery payload"); };
  const u8 = () => { need(1); return payload[i++]; };
  const u16 = () => { need(2); const v = payload[i] | (payload[i + 1] << 8); i += 2; return v; };
  const str = () => { const n = u8(); need(n); const s = new TextDecoder().decode(payload.subarray(i, i + n)); i += n; return s; };
  const version = u8(); u8();            // version, reserved
  const device = str(), fw = str();
  const count = u8();
  const modules = [];
  for (let m = 0; m < count; m++) {
    const rec = { id: u8(), name: str(), app: str(), desc: str(), protocol: "", protocolVersion: 0 };
    // Version 2 records also carry [protocol str][protocol_version u16 LE].
    // Records carry no length, so a payload version newer than
    // DISCOVERY_VERSION_KNOWN is parsed with the exact version-2 record
    // layout: a future version may only append bytes AFTER the record list
    // (reported as `trailing`, ignored), never inside a record.
    if (version >= 2) { rec.protocol = str(); rec.protocolVersion = u16(); }
    modules.push(rec);
  }
  return { version, device, fw, modules, trailing: payload.length - i };
}
// ---- module id resolution (identical in every espp console) --------------
// The dispatcher module byte is a routing key, not the identity of a
// service: a device may serve any protocol on any id. Identity is what the
// device advertises in its ListModules reply -- the protocol id first
// (e.g. "espp.ota"), then the hosted app filename, then the module name.
// Latest discovery payload version these helpers understand.
const DISCOVERY_VERSION_KNOWN = 2;
// info: parseDiscovery() output, or null when the device did not answer.
// ident: { protocol, protocolVersion, app, name, fallback, override } -- the
//   identity this console implements; `override` (from ?module=) wins.
// Returns { id, source: "override"|"protocol"|"app"|"name"|"default",
//           protocolVersion (advertised by the chosen module, else null),
//           warnings: [strings], notes: [informational strings] }.
function resolveModuleId(info, ident) {
  const norm = (s) => String(s == null ? "" : s).trim().toLowerCase();
  const base = (s) => { const n = norm(s).split("?")[0].split("#")[0]; return n.slice(n.lastIndexOf("/") + 1); };
  const list = (info && Array.isArray(info.modules)) ? info.modules : null;
  const label = (m) => (m.name || m.protocol || "?") + " (#" + m.id + ")";
  const want = String(ident.protocol || "");
  const warnings = [], notes = [];
  if (info && info.version > DISCOVERY_VERSION_KNOWN)
    warnings.push("discovery payload v" + info.version + " is newer than this console understands (v" + DISCOVERY_VERSION_KNOWN + "); parsed with the v" + DISCOVERY_VERSION_KNOWN + " record layout");
  if (info && info.trailing > 0)
    notes.push("ignoring " + info.trailing + " trailing byte(s) after the module list (discovery v" + info.version + ")");
  // Finish with the chosen module (m may be null when unknown), checking
  // that it speaks the protocol we implement, at a version we support.
  const done = (m, source) => {
    const v = (m && Number.isInteger(m.protocolVersion)) ? m.protocolVersion : null;
    if (m && want && m.protocol && m.protocol !== want)
      warnings.push("module #" + m.id + " advertises protocol " + m.protocol + ", not " + want);
    else if (v && Number.isInteger(ident.protocolVersion) && v !== ident.protocolVersion)
      warnings.push("device speaks " + (m.protocol || want) + " v" + v + ", this console supports v" + ident.protocolVersion);
    return { id: m ? m.id : ident.fallback, source, protocolVersion: v, warnings, notes };
  };
  const ov = ident.override;
  if (Number.isInteger(ov) && ov >= 0 && ov <= 0xEF) { // 0xF0..0xFF: reserved (dispatcher / meta)
    const m = list ? list.find((x) => x.id === ov) : null;
    if (list && !m) warnings.push("module #" + ov + " was requested but the device does not advertise it");
    const r = done(m, "override"); r.id = ov; return r;
  }
  if (list) {
    const byProto = want ? list.filter((m) => m.protocol === want) : [];
    if (byProto.length > 1)
      warnings.push("several modules speak " + want + " (" + byProto.map(label).join(", ") + "); using the first -- add ?module=N to the URL to pick another");
    if (byProto.length) return done(byProto[0], "protocol");
    const wantApp = base(ident.app), wantName = norm(ident.name);
    const byApp = wantApp ? list.find((m) => base(m.app) === wantApp) : null;
    if (byApp) return done(byApp, "app");
    const byName = wantName ? list.find((m) => norm(m.name) === wantName) : null;
    if (byName) return done(byName, "name");
    warnings.push("the device does not advertise " + (want || ident.name || ident.app) + " (advertised: " + (list.map(label).join(", ") || "none") + "); using the default module #" + ident.fallback);
  }
  return { id: ident.fallback, source: "default", protocolVersion: null, warnings, notes };
}
// The ?module=N query parameter (decimal or 0x..) overrides discovery; the
// Device Hub links each console this way. Null when absent or invalid.
function moduleOverrideFromQuery(search) {
  const raw = new URLSearchParams(search || "").get("module");
  if (raw == null || raw.trim() === "") return null;
  // the WHOLE token must be a decimal or 0x-hex integer (parseInt would
  // accept "9oops" as 9); anything else is invalid and ignored
  const m = /^(?:0x([0-9a-f]+)|([0-9]+))$/i.exec(raw.trim());
  if (!m) return null;
  const n = m[1] !== undefined ? Number.parseInt(m[1], 16) : Number.parseInt(m[2], 10);
  return (Number.isInteger(n) && n >= 0 && n <= 0xEF) ? n : null; // 0xF0..0xFF are reserved
}
// One log line saying how a module id was chosen.
function describeModuleChoice(label, r, ident, info) {
  const how = r.source === "override" ? "from ?module=" :
              r.source === "protocol" ? "advertises " + ident.protocol + (r.protocolVersion ? " v" + r.protocolVersion : "") :
              r.source === "app" ? "advertised as app " + ident.app :
              r.source === "name" ? "advertised as \"" + ident.name + "\"" :
              info ? "default" : "default; the device did not answer discovery";
  return label + " module: #" + r.id + " (" + how + ")";
}
