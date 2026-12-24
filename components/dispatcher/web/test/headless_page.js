// Drive a web app in headless Chrome over the DevTools protocol, with no
// dependencies (Node >= 22 has a global WebSocket): open the page, evaluate
// expressions in it, wait for conditions, click by selector. Used by the
// end-to-end tests that run the apps against a virtual device.
//
//   const { openPage, findChrome } = require(".../headless_page.js");
//   const page = await openPage("file:///.../can_bridge_console.html");
//   await page.click("#connectVirtualBtn");
//   await page.waitFor(() => document.getElementById("status").textContent === "Connected");
//   await page.close();
//
// Expressions are functions (stringified and called in the page) or strings.
"use strict";
const { spawn } = require("child_process");
const fs = require("fs");
const os = require("os");
const path = require("path");

function findChrome() {
  if (process.env.CHROME) return process.env.CHROME;
  const candidates = ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
                      "/usr/bin/google-chrome", "/usr/bin/google-chrome-stable", "/usr/bin/chromium",
                      "/usr/bin/chromium-browser"];
  return candidates.find((c) => fs.existsSync(c)) || null;
}

async function openPage(url, opts = {}) {
  const chrome = opts.chrome || findChrome();
  if (!chrome) throw new Error("no Chrome found (set CHROME=/path/to/chrome)");
  const profile = fs.mkdtempSync(path.join(os.tmpdir(), "espp-headless-"));
  const proc = spawn(chrome, ["--headless=new", "--disable-gpu", "--no-first-run", "--no-default-browser-check",
                              "--remote-debugging-port=0", "--user-data-dir=" + profile,
                              "--window-size=1280,1000", "about:blank"], { stdio: ["ignore", "ignore", "pipe"] });
  const port = await new Promise((resolve, reject) => {
    let err = "";
    const timer = setTimeout(() => reject(new Error("Chrome did not start: " + err)), 20000);
    proc.stderr.on("data", (d) => {
      err += d;
      const m = /DevTools listening on ws:\/\/[^:]+:(\d+)\//.exec(err);
      if (m) { clearTimeout(timer); resolve(Number(m[1])); }
    });
    proc.on("exit", (code) => { clearTimeout(timer); reject(new Error("Chrome exited (" + code + "): " + err)); });
  });
  const targets = await (await fetch("http://127.0.0.1:" + port + "/json/list")).json();
  const target = targets.find((t) => t.type === "page");
  const ws = new WebSocket(target.webSocketDebuggerUrl);
  await new Promise((resolve, reject) => { ws.onopen = resolve; ws.onerror = reject; });
  let nextId = 1;
  const pending = new Map();
  const errors = [];   // uncaught exceptions in the page
  const console_ = []; // console messages
  ws.onmessage = (ev) => {
    const msg = JSON.parse(ev.data);
    if (msg.id && pending.has(msg.id)) {
      const { resolve, reject } = pending.get(msg.id);
      pending.delete(msg.id);
      if (msg.error) reject(new Error(msg.error.message)); else resolve(msg.result);
    } else if (msg.method === "Runtime.exceptionThrown") {
      errors.push(msg.params.exceptionDetails.exception
        ? msg.params.exceptionDetails.exception.description : msg.params.exceptionDetails.text);
    } else if (msg.method === "Runtime.consoleAPICalled") {
      console_.push(msg.params.type + ": " + msg.params.args.map((a) => a.value !== undefined ? a.value : a.description).join(" "));
    }
  };
  const send = (method, params = {}) => new Promise((resolve, reject) => {
    const id = nextId++;
    pending.set(id, { resolve, reject });
    ws.send(JSON.stringify({ id, method, params }));
  });
  await send("Runtime.enable");
  await send("Page.enable");
  const loaded = new Promise((resolve) => {
    const prev = ws.onmessage;
    ws.onmessage = (ev) => { prev(ev); if (JSON.parse(ev.data).method === "Page.loadEventFired") resolve(); };
  });
  await send("Page.navigate", { url });
  await loaded;

  const page = {
    errors, console: console_,
    send, // a DevTools protocol command, for what the page cannot do to itself (a dark theme, real input)
    // evaluate fn (a function, called with args, or an expression string); awaits promises
    async eval(fn, ...args) {
      const expression = typeof fn === "function" ? "(" + fn.toString() + ")(..." + JSON.stringify(args) + ")" : fn;
      const r = await send("Runtime.evaluate", { expression, awaitPromise: true, returnByValue: true });
      if (r.exceptionDetails)
        throw new Error("in page: " + (r.exceptionDetails.exception ? r.exceptionDetails.exception.description : r.exceptionDetails.text));
      return r.result.value;
    },
    // poll fn(...args) until it returns something truthy (which is returned)
    async waitFor(fn, ms = 5000, what, ...args) {
      const deadline = Date.now() + ms;
      for (;;) {
        const v = await page.eval(fn, ...args);
        if (v) return v;
        if (Date.now() > deadline) throw new Error("timed out waiting for " + (what || fn.toString().slice(0, 120)));
        await new Promise((r) => setTimeout(r, 50));
      }
    },
    click(selector) {
      return page.eval((s) => {
        const el = document.querySelector(s);
        if (!el) throw new Error("no " + s);
        if (el.disabled) throw new Error(s + " is disabled");
        el.click();
        return true;
      }, selector);
    },
    // set an input / select / checkbox and fire the events a user's edit would
    set(selector, value) {
      return page.eval((s, v) => {
        const el = document.querySelector(s);
        if (!el) throw new Error("no " + s);
        if (el.type === "checkbox") el.checked = !!v; else el.value = v;
        el.dispatchEvent(new Event("input", { bubbles: true }));
        el.dispatchEvent(new Event("change", { bubbles: true }));
        return true;
      }, selector, value);
    },
    text(selector) {
      return page.eval((s) => { const el = document.querySelector(s); return el ? el.textContent : null; }, selector);
    },
    async close() {
      try { ws.close(); } catch (_) {}
      if (proc.exitCode === null) {
        proc.kill();
        await new Promise((r) => proc.once("exit", r).once("error", r));
      }
      // Chrome's helper processes may still be writing the profile for a
      // moment after the browser exits: retry, and never fail a test over
      // removing a temporary directory
      try { fs.rmSync(profile, { recursive: true, force: true, maxRetries: 10, retryDelay: 100 }); } catch (_) {}
    },
  };
  return page;
}

module.exports = { openPage, findChrome };
