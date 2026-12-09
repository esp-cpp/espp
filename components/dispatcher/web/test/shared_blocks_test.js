#!/usr/bin/env node
// Every web app's copies of the shared JavaScript blocks match
// components/dispatcher/web/shared/ (what `splice_shared.js --check` checks),
// and the splicing itself: indentation, pages without a block, broken markers.
//
//   node components/dispatcher/web/test/shared_blocks_test.js
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");
const S = require("../shared/splice_shared.js");

// ---- every page is up to date ------------------------------------------------
const pages = S.findPages();
let carriers = 0;
const stale = [];
for (const file of pages) {
  const rel = path.relative(S.ROOT, file);
  const src = fs.readFileSync(file, "utf8");
  const out = S.splice(src, rel);
  if (out.used.length) carriers++;
  if (out.src !== src) stale.push(rel);
}
assert.deepStrictEqual(stale, [], "stale pages (run node components/dispatcher/web/shared/splice_shared.js): " + stale.join(", "));
assert.ok(carriers >= 19, "only " + carriers + " pages carry shared blocks");
console.log("PASS " + carriers + " pages carry up-to-date copies of the shared blocks");

// Each block's carriers, so a page that silently lost its markers shows up here.
const expected = {
  "stream frame": 14, // every page that speaks stream_frame: 13 consoles and the hub
  "can bridge": 2, // the CAN bridge console and the DS402 panel
  "virtual device": 5, // the CAN bridge console and DS402 panel (virtual CAN bridge), the Gamepad Map console, the Control Lab, the Drive Lab
  "module discovery": 13, // every dispatcher-module console
  "connection helpers": 14, // ... and the hub
  "app navigation": 22, // every web app
  "app hand-back": 13, // every dispatcher-module console
  "plant spec": 2, // the Control Lab and the Drive Lab
};
for (const block of S.BLOCKS) {
  const n = pages.filter((f) => S.splice(fs.readFileSync(f, "utf8"), f).used.includes(block.name)).length;
  assert.strictEqual(n, expected[block.name], block.name + ": carried by " + n + " pages");
}
console.log("PASS each block is carried by the expected pages");

// Every page's inline scripts still parse: a shared block that declares a name
// the page also declares would be a SyntaxError that breaks the whole page.
const vm = require("vm");
let scripts = 0;
for (const file of pages) {
  const rel = path.relative(S.ROOT, file);
  const src = fs.readFileSync(file, "utf8");
  const re = /<script\b([^>]*)>([\s\S]*?)<\/script\b[^>]*>/gi;
  let m;
  while ((m = re.exec(src))) {
    const attrs = m[1] || "";
    if (/\bsrc\s*=/i.test(attrs) || !m[2].trim()) continue;
    // a module script's imports cannot be parsed as a classic script; check the rest
    const code = /\btype\s*=\s*["']?module\b/i.test(attrs) ? m[2].replace(/^\s*import\b[^;]*;/gm, "") : m[2];
    assert.doesNotThrow(() => new vm.Script(code, { filename: rel }), rel + ": an inline script does not parse");
    scripts++;
  }
}
console.log("PASS all " + scripts + " inline scripts in " + pages.length + " pages parse");

// The symlinked page is not visited twice.
assert.ok(!pages.some((f) => f.endsWith("bldc_haptics/web/haptics_console.html")), "symlinked page listed");

// ---- splicing ------------------------------------------------------------------
const nav = S.BLOCKS.find((b) => b.name === "app navigation");
const shared = new Map([["app navigation", "function a() {\n  return 1;\n}\n\nconst b = 2;"]]);
const page = [
  "<script>",
  "      // --- begin app navigation (an older comment) ---",
  "      old code",
  "      // --- end app navigation ---",
  "      keep();",
  "</script>",
].join("\n");
const out = S.splice(page, "page.html", shared);
assert.deepStrictEqual(out.used, ["app navigation"]);
assert.strictEqual(out.src, [
  "<script>",
  "      " + S.beginLine(nav),
  "      function a() {",
  "        return 1;",
  "      }",
  "", // blank lines stay blank (no trailing whitespace)
  "      const b = 2;",
  "      " + S.endLine(nav),
  "      keep();",
  "</script>",
].join("\n"));
assert.strictEqual(S.splice(out.src, "page.html", shared).src, out.src, "splicing is idempotent");
console.log("PASS a block is re-indented to its markers and splicing is idempotent");

const plain = "<script>\n  nothing shared here\n</script>";
assert.deepStrictEqual(S.splice(plain, "plain.html", shared), { src: plain, used: [] });
console.log("PASS a page without markers is left alone");

assert.throws(() => S.splice("  // --- begin app navigation ---\n  x\n", "broken.html", shared), /no "\/\/ --- end app navigation ---"/);
assert.throws(
  () => S.splice("  // --- begin app navigation ---\n  // --- end app navigation ---\n  // --- begin app navigation ---\n  // --- end app navigation ---\n", "twice.html", shared),
  /appears twice/);
console.log("PASS a missing end marker or a doubled block is an error");
