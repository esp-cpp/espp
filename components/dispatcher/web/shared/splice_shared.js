#!/usr/bin/env node
// Copies the shared JavaScript blocks (the other files in this directory,
// components/dispatcher/web/shared/) into every web app that carries them. Each app stays one self-contained HTML
// page (it works from file:// and the docs publish it as is), so the blocks
// are spliced in rather than loaded:
//
//     // --- begin <block> (copy of components/dispatcher/web/shared/<file>: ...) ---
//     ...the block, at the marker's indentation...
//     // --- end <block> ---
//
// Edit the shared file, never the copy in a page, then run
//
//   node components/dispatcher/web/shared/splice_shared.js           # rewrite the pages
//   node components/dispatcher/web/shared/splice_shared.js --check   # list stale pages, exit 1 if any
//
// A page opts in to a block by carrying its begin / end markers (copy them, with
// anything between them, from any page that has the block). The --check run is
// part of the host tests (web/test/shared_blocks_test.js).
"use strict";
const fs = require("fs");
const path = require("path");

const ROOT = path.resolve(__dirname, "..", "..", "..", "..");
const SHARED_DIR = __dirname;
const SHARED_REL = "components/dispatcher/web/shared";

// name in the markers -> file in shared/ and which pages carry it
const BLOCKS = [
  // the stream_frame wire format: constants, crc32, encodeFrame, StreamParser:
  // every page that speaks an espp protocol over stream_frame
  { name: "stream frame", file: "stream_frame.js" },
  // the CAN bridge module's messages: the CAN bridge console and the DS402 panel
  { name: "can bridge", file: "can_bridge.js" },
  // parseDiscovery / resolveModuleId / moduleOverrideFromQuery / describeModuleChoice:
  // every dispatcher-module console (the hub has its own, stricter parser)
  { name: "module discovery", file: "module_discovery.js" },
  // parseConnectParams, permitted-device matching, the reconnect supervisor:
  // every dispatcher-module console and the hub
  { name: "connection helpers", file: "connection_helpers.js" },
  // the Device Hub / All apps links: every web app
  { name: "app navigation", file: "app_navigation.js" },
  // handing a connected device back to the hub: every dispatcher-module console
  { name: "app hand-back", file: "app_hand_back.js" },
  // the "virtual device" transport over a device compiled to WebAssembly: the
  // CAN bridge console and the DS402 panel (the virtual CAN bridge), and the
  // Gamepad Map console (the virtual gamepad map device), the Control Lab
  // (the virtual control loop) and the Drive Lab (the virtual differential drive)
  { name: "virtual device", file: "virtual_device.js" },
  // espp.plant/1 plant specs (parsePlantSpec, mirroring espp::Plant's model
  // builders): the Control Lab, which loads a simulated plant into a control
  // loop, and the Drive Lab, which loads the simulated wheel motors
  { name: "plant spec", file: "plant_spec.js" },
];

function beginLine(block) {
  return `// --- begin ${block.name} (copy of ${SHARED_REL}/${block.file}: edit that, then run splice_shared.js) ---`;
}
function endLine(block) {
  return `// --- end ${block.name} ---`;
}

// Every HTML page under components/, except third-party trees and build output.
// A symlinked page (bldc_haptics/web/haptics_console.html) is its target's copy.
function findPages(dir = path.join(ROOT, "components"), out = []) {
  for (const entry of fs.readdirSync(dir, { withFileTypes: true })) {
    if (entry.isSymbolicLink()) continue;
    if (entry.isDirectory()) {
      if (["detail", "build", "node_modules", ".git"].includes(entry.name)) continue;
      findPages(path.join(dir, entry.name), out);
    } else if (entry.name.endsWith(".html")) {
      out.push(path.join(dir, entry.name));
    }
  }
  return out.sort();
}

function readShared(block) {
  const text = fs.readFileSync(path.join(SHARED_DIR, block.file), "utf8");
  return text.endsWith("\n") ? text.slice(0, -1) : text;
}

function escapeRegExp(text) {
  return text.replace(/[.*+?^${}()|[\]\\\-]/g, "\\$&");
}

// The page with every block it carries replaced by the shared copy.
function splice(src, rel, shared = new Map(BLOCKS.map((b) => [b.name, readShared(b)]))) {
  const used = [];
  for (const block of BLOCKS) {
    const beginRe = new RegExp(`^([ \\t]*)// --- begin ${escapeRegExp(block.name)}\\b.*$`, "m");
    const m = beginRe.exec(src);
    if (!m) continue;
    const indent = m[1];
    const endMarker = indent + endLine(block);
    const endAt = src.indexOf("\n" + endMarker, m.index);
    if (endAt < 0) throw new Error(`${rel}: "${block.name}" has a begin marker but no "${endLine(block)}"`);
    if (beginRe.exec(src.slice(m.index + m[0].length))) throw new Error(`${rel}: "${block.name}" appears twice`);
    const body = shared.get(block.name).split("\n").map((line) => (line ? indent + line : line)).join("\n");
    const replacement = indent + beginLine(block) + "\n" + body + "\n" + endMarker;
    src = src.slice(0, m.index) + replacement + src.slice(endAt + 1 + endMarker.length);
    used.push(block.name);
  }
  return { src, used };
}

function main(argv) {
  const check = argv.includes("--check");
  const stale = [];
  let carriers = 0;
  for (const file of findPages()) {
    const rel = path.relative(ROOT, file);
    const src = fs.readFileSync(file, "utf8");
    const out = splice(src, rel);
    if (out.used.length) carriers++;
    if (out.src === src) continue;
    stale.push(rel);
    if (!check) fs.writeFileSync(file, out.src);
  }
  if (check) {
    if (stale.length) {
      console.error("These pages differ from " + SHARED_REL + "/ (run node components/dispatcher/web/shared/splice_shared.js):");
      for (const rel of stale) console.error("  " + rel);
      return 1;
    }
    console.log(`OK ${carriers} pages carry up-to-date shared blocks`);
    return 0;
  }
  console.log(stale.length ? "Updated:\n  " + stale.join("\n  ") : `Nothing to update (${carriers} pages)`);
  return 0;
}

module.exports = { BLOCKS, beginLine, endLine, findPages, splice, ROOT, SHARED_DIR };

if (require.main === module) process.exit(main(process.argv.slice(2)));
