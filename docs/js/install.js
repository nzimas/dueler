// SPDX-License-Identifier: MIT
// Dueler installer page, as steps: 1 connect, 2 prepare, 3 restart, 4 install, done.
//   M-VAVE firmware   2 writes the installer over Web MIDI (mixerinstall.js), 3 the power cycle, 4 DFU
//   Dueler            2 restarts it into the bootloader (a SysEx over Web MIDI), 4 DFU
//   bootloader        straight to 4
// DFU is smcpad.js's engine (window.SMCPAD). Derived from 12-Step Program's installer page.
import { prepare, findStock, InstallError } from "./mixerinstall.js";

const SMCPAD = window.SMCPAD;
const VID = 0x1209, PID_DFU = 0x0002;
// What the application answers to: restart into the bootloader (mixer_app.c, sysex_done).
const ENTER_BOOT = [0xf0, 0x7d, 0x4d, 0x70, 0xf7];
// Dueler's USB-MIDI port; earlier builds of the open firmware named it "SMC-Mixer open fw".
const APP_NAME = /dueler|smc-mixer drone|smc-mixer open fw/i;
const $ = (s, root = document) => root.querySelector(s);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const steps = [1, 2, 3, 4, 5].map((n) => $(`#s${n}`));
let files = null, midi = null, mode = null, stock = null, version = "";

function step(n, state, summary = "") {
  const el = steps[n - 1];
  el.dataset.state = state;
  $(".sum", el).textContent = summary;
}
function open(n) {
  steps.forEach((el, i) => { if (el.dataset.state === "active" && i !== n - 1) el.dataset.state = "pending"; });
  step(n, "active");
  steps[n - 1].scrollIntoView({ block: "nearest", behavior: "smooth" });
}
function msg(n, text, kind = "") {
  const m = $(".msg", steps[n - 1]);
  m.textContent = text;
  m.className = "msg" + (kind ? " " + kind : "");
}
function bar(n, pct) {
  const b = $(".bar", steps[n - 1]);
  b.hidden = pct === null;
  if (pct !== null) b.firstElementChild.style.width = `${pct}%`;
}
const guard = (e) => { e.preventDefault(); e.returnValue = ""; };
function busy(on, ...buttons) {
  buttons.forEach((b) => { b.disabled = on; });
  if (on) window.addEventListener("beforeunload", guard);
  else window.removeEventListener("beforeunload", guard);
}
function fail(n, e) {
  if (e && e.name === "NotFoundError") return msg(n, "Nothing picked. Press the button again.", "bad");
  msg(n, (e instanceof InstallError ? e.message : `Unexpected error: ${e && e.message}`) + " Try again, or reload the page.", "bad");
}

async function sha256(bytes) {
  const d = new Uint8Array(await crypto.subtle.digest("SHA-256", bytes));
  return [...d].map((b) => b.toString(16).padStart(2, "0")).join("");
}

async function load() {
  for (let n = 1; n <= 5; n++) step(n, n === 1 ? "active" : "pending");
  try {
    if (!navigator.requestMIDIAccess || !navigator.usb) throw new Error("This browser cannot reach the Mixer. Use desktop Chrome, Edge or Opera.");
    if (!window.isSecureContext) throw new Error("Open this page over https.");
    const meta = await (await fetch("firmware/latest.json", { cache: "no-store" })).json();
    const got = {};
    for (const [key, f] of Object.entries(meta.files)) {
      const r = await fetch(`firmware/${f.file}`, { cache: "no-store" });
      if (!r.ok) throw new Error(`${f.file}: HTTP ${r.status}`);
      got[key] = new Uint8Array(await r.arrayBuffer());
      if ((await sha256(got[key])) !== f.sha256) throw new Error("The firmware did not download intact. Reload the page.");
    }
    const v = SMCPAD.validateAppArea(got.app, meta.files.app.file);
    if (!v.ok) throw new Error(`The firmware file is not valid: ${v.reason}.`);
    files = { app: got.app.subarray(0, v.size), install: got.install, bootArea: got.boot };
    version = meta.version;
    $("#fw").textContent = `Firmware: Dueler build ${version}.`;
    $("#connect").disabled = !$("#agree").checked;
  } catch (e) {
    msg(1, e.message, "bad");
  }
}

const dfuGranted = async () => (await navigator.usb.getDevices()).find((d) => d.vendorId === VID && d.productId === PID_DFU) || null;
const appOutput = () => midi && [...midi.outputs.values()].find((p) => APP_NAME.test(p.name || ""));
const appPort = () => midi && [...midi.inputs.values()].some((p) => APP_NAME.test(p.name || ""));

async function connect() {
  const btn = $("#connect");
  busy(true, btn);
  msg(1, "Looking…");
  try {
    if (!midi) {
      try { midi = await navigator.requestMIDIAccess({ sysex: true }); } catch {
        throw new InstallError("midi", "MIDI access was refused. Allow it in the site settings, then reload.");
      }
    }
    if (stock) { stock.link.close(); stock = null; }
    // Dueler first: its port is never the stock firmware's, and it needs no service query.
    if (await dfuGranted()) mode = "boot";
    else if (appOutput()) mode = "app";
    else if ((stock = await findStock(midi))) mode = "stock";
    else throw new InstallError("none", "No SMC-Mixer found. Is it on, with a data cable, and no other MIDI app open?");
    msg(1, "");
    if (mode === "stock") {
      step(1, "done", "M-VAVE firmware");
      $(".title", steps[1]).textContent = "Prepare";
      $(".what", steps[1]).textContent = "Writes a small installer to the Mixer. About 30 seconds.";
      open(2);
    } else if (mode === "app") {
      step(1, "done", "Dueler, to update");
      $(".title", steps[1]).textContent = "Update mode";
      $(".what", steps[1]).textContent = "Restarts the Mixer into update mode. Your settings and sessions stay.";
      open(2);
    } else {
      step(1, "done", "waiting for the firmware");
      step(2, "skipped", "not needed");
      step(3, "skipped", "not needed");
      open(4);
    }
  } catch (e) {
    fail(1, e);
  }
  busy(false, btn);
}

async function stepTwo() {
  const btn = $("#prepare");
  busy(true, btn);
  try {
    if (mode === "stock") {
      bar(2, 0);
      await prepare(stock.link, files, (k, a) => {
        if (k === "check") msg(2, "Reading the Mixer…");
        if (k === "write") { msg(2, `Writing ${a}%`); bar(2, a); }
        if (k === "verify") msg(2, "Checking…");
        if (k === "sector0") msg(2, "Finishing…");
      });
      stock.link.close();
      stock = null;
      bar(2, null);
      msg(2, "");
      step(2, "done", "installer written");
      open(3);
    } else {
      const out = appOutput();
      if (!out) throw new InstallError("none", "Dueler is no longer there. Plug the Mixer in again.");
      msg(2, "Restarting…");
      out.send(ENTER_BOOT);
      msg(2, "");
      step(2, "done", "in update mode");
      step(3, "skipped", "not needed");
      open(4);
      // A Mixer this browser was given before comes straight back; otherwise it is picked in step 4.
      let dev = null;
      for (let i = 0; i < 40 && !(dev = await dfuGranted()); i++) await sleep(250);
      if (dev) await flash(dev);
    }
  } catch (e) {
    fail(steps[1].dataset.state === "active" ? 2 : 4, e);
  }
  busy(false, btn);
}

async function pick() {
  return (await dfuGranted()) || (await navigator.usb.requestDevice({ filters: [{ vendorId: VID, productId: PID_DFU }] }));
}

async function stepThree() {
  const btn = $("#continue");
  busy(true, btn);
  try {
    const dev = await pick();
    msg(3, "");
    step(3, "done", "Mixer found");
    open(4);
    await flash(dev);
  } catch (e) {
    fail(steps[2].dataset.state === "active" ? 3 : 4, e);
  }
  busy(false, btn);
}

async function stepFour() {
  const btn = $("#write");
  busy(true, btn);
  try {
    await flash(await pick());
  } catch (e) {
    fail(4, e);
  }
  busy(false, btn);
}

async function flash(device) {
  const s = steps[3];
  $("#write", s).hidden = true;
  $(".hint", s).hidden = true;
  try {
    msg(4, "Writing… keep the Mixer connected.");
    bar(4, 0);
    const dfu = new SMCPAD.Dfu(device);
    try {
      await dfu.open();
      await dfu.download(0, files.app, {
        block: (n, total) => { const p = Math.round((100 * n) / total); bar(4, p); msg(4, `Writing ${p}%`); },
        manifest: () => msg(4, "Checking…"),
      });
    } finally {
      await dfu.close();
    }
    msg(4, "Starting…");
    for (let i = 0; i < 80 && !appPort(); i++) await sleep(250);
    bar(4, null);
    msg(4, "");
    step(4, "done", "firmware written");
    open(5);
    if (!appPort()) $(".sum", steps[4]).textContent = "if the lights stay dark, switch it off and on";
  } catch (e) {
    bar(4, null);
    $("#write", s).hidden = false;
    $(".hint", s).hidden = false;
    throw e;
  }
}

$("#agree").addEventListener("change", (e) => { $("#connect").disabled = !files || !e.target.checked; });
$("#connect").addEventListener("click", connect);
$("#prepare").addEventListener("click", stepTwo);
$("#continue").addEventListener("click", stepThree);
$("#write").addEventListener("click", stepFour);
load();
