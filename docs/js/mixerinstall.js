// SPDX-License-Identifier: MIT
// Dueler installer for an SMC-Mixer that runs M-VAVE's stock firmware: a port of
// open-smc-mixer's host/install_from_stock.py --board mixer, sinco_flash.py, jlimage.py and
// bootpkg.py (MIT) to the browser, over Web MIDI. Derived from 12-Step Program's installer for
// the SMC-PAD Pocket; what differs is the mixer's flash layout (fw/boot/boot.h, BOARD_SMC_MIXER).
//
// Over the stock firmware's SINCO service commands (USB-MIDI SysEx on its "Private" port) it
// writes a small installer and the bootloader into free flash and points sector 0 at the
// installer. After the next power-up the installer replaces the stock firmware with the
// bootloader, which comes up as DFU 1209:0002; the page then writes Dueler over WebUSB.
// No DOM here: the page (install.js) drives it, and tests run it under Node.

export const INSTALL_DIR = 0x41000;      // fw/boot/boot.h
export const STAGE = 0x43000;
export const STAGE_END = 0x68000;         // the mixer: all of 0x41000..0x68000 is blank stock VM space
// The stock app area fills 0x1000..0x24000 and the stock VM starts there: the installer erases
// all of it (and the rest of the stock VM, up to the factory data at 0x7B000).
export const ERASE_STOCK = 0x24000;
// Our VM, as the bootloader's and the application's directories declare it (host/package_fw.sh).
const VM = [0x77000, 0x4000];
export const DEST = 0x1000;
const STAGE_MAGIC = 0x49434d53;          // "SMCI"
const PAYLOAD_OFF = 0x1000;
const AREA_BASE = 0x1000;
const AREA_VMA = 0x1e00000;
// The SFC key the BR25 ROM uses for the SMC-Mixer, as for the SMC-PADs: 0x980F (the installer
// itself takes the chip's key from the ROM at run time).
const CHIPKEY = 0x980f;
const SECTOR = 0x1000;
const CHUNK = 1024;                      // the stock firmware's write limit (2048 corrupts)
const READ = 256;
const DIR_ENTRIES = 9;
const ENTRY = 32;

export class InstallError extends Error {
  constructor(code, message) {
    super(message);
    this.code = code;
  }
}

// ------------------------------------------------------------------------------ checksums

export function crc16(data, crc = 0) {
  for (let i = 0; i < data.length; i++) {
    crc ^= data[i] << 8;
    for (let b = 0; b < 8; b++) crc = crc & 0x8000 ? ((crc << 1) ^ 0x1021) & 0xffff : (crc << 1) & 0xffff;
  }
  return crc;
}

const CRC32_TABLE = (() => {
  const t = new Uint32Array(256);
  for (let n = 0; n < 256; n++) {
    let c = n;
    for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
    t[n] = c >>> 0;
  }
  return t;
})();

export function crc32(data) {
  let c = 0xffffffff;
  for (let i = 0; i < data.length; i++) c = CRC32_TABLE[(c ^ data[i]) & 0xff] ^ (c >>> 8);
  return (c ^ 0xffffffff) >>> 0;
}

// ------------------------------------------------------------------------------ ciphers

function encCipher(buf, off, size, key = 0xffff) {
  for (let i = 0; i < size; i++) {
    buf[off + i] ^= key & 0xff;
    key = ((key << 1) ^ (key & 0x8000 ? 0x1021 : 0)) & 0xffff;
  }
}

/** Plaintext meant for flash offset `at` -> the bytes to store there (symmetric). */
export function sfcEncryptAt(data, at, key = CHIPKEY) {
  const out = Uint8Array.from(data);
  const base = AREA_BASE - at;
  for (let i = 0; i < out.length; i += 32)
    encCipher(out, i, Math.min(out.length - i, 32), (key ^ ((i - base) >> 2)) & 0xffff);
  return out;
}

let keystream = null;
export function sector0Keystream() {
  if (!keystream) {
    keystream = new Uint8Array(SECTOR);
    for (let off = 0; off < SECTOR; off += 256) encCipher(keystream, off, 256);
  }
  return keystream;
}

const xor = (a, b) => a.map((x, i) => x ^ b[i]);
const u32 = (b, o) => (b[o] | (b[o + 1] << 8) | (b[o + 2] << 16) | (b[o + 3] << 24)) >>> 0;
const u16 = (b, o) => b[o] | (b[o + 1] << 8);
function put32(b, o, v) { b[o] = v & 0xff; b[o + 1] = (v >>> 8) & 0xff; b[o + 2] = (v >>> 16) & 0xff; b[o + 3] = (v >>> 24) & 0xff; }
function put16(b, o, v) { b[o] = v & 0xff; b[o + 1] = (v >>> 8) & 0xff; }
const same = (a, b) => a.length === b.length && a.every((x, i) => x === b[i]);

// ------------------------------------------------------------------------------ sector 0

function sector0Entries(stored) {
  const out = [];
  for (let off = 0x20; off < 0x200; off += ENTRY) {
    const e = stored.slice(off, off + ENTRY);
    encCipher(e, 0, ENTRY);
    if (crc16(e.subarray(2)) !== u16(e, 0)) break;
    out.push([off, e]);
  }
  return out;
}

const APP_DIR_HEAD = new TextEncoder().encode("app_dir_head");

export function appDirHead(stored) {
  for (const [off, e] of sector0Entries(stored))
    if (same(e.subarray(16, 28), APP_DIR_HEAD)) return { off, target: u32(e, 4) };
  throw new InstallError("layout", "Sector 0 has no app_dir_head entry: not a layout this installer knows.");
}

export function sector0WithAppDir(stored, target) {
  const { off } = appDirHead(stored);
  const e = stored.slice(off, off + ENTRY);
  encCipher(e, 0, ENTRY);
  put32(e, 4, target);
  put16(e, 0, crc16(e.subarray(2)));
  encCipher(e, 0, ENTRY);
  const out = Uint8Array.from(stored);
  out.set(e, off);
  return out;
}

// ------------------------------------------------------------------------------ directory

class Entry {
  constructor(raw) {
    this.hdrCrc = u16(raw, 0);
    this.dataCrc = u16(raw, 2);
    this.offset = u32(raw, 4);
    this.size = u32(raw, 8);
    this.rest = raw.slice(12, 32);     // attr, resvd, index, name, tag
  }
  get name() {
    const n = this.rest.subarray(4, 16);
    let end = n.findIndex((c) => c === 0 || c === 0xff);
    return new TextDecoder().decode(n.subarray(0, end < 0 ? 12 : end));
  }
  pack(fixCrc = true) {
    const b = new Uint8Array(ENTRY);
    put16(b, 2, this.dataCrc);
    put32(b, 4, this.offset);
    put32(b, 8, this.size);
    b.set(this.rest, 12);
    if (fixCrc) this.hdrCrc = crc16(b.subarray(2));
    put16(b, 0, this.hdrCrc);
    return b;
  }
  clone() { return new Entry(this.pack(false)); }
}

export function readDir(image, base = 0) {
  const out = [];
  for (let i = 0; i < DIR_ENTRIES; i++) out.push(new Entry(image.subarray(base + i * ENTRY, base + (i + 1) * ENTRY)));
  return out;
}

/** jlimage.build_app_area: directory + app.bin + cfg_tool.bin, plaintext. */
export function buildAppArea(app, cfg, template, entryVma, vm, prctSize) {
  const [head, appE, cfgE] = template.slice(0, 3).map((e) => e.clone());
  const appOff = 0x120;
  let cfgOff = appOff + app.length;
  if (cfgOff % 4) cfgOff += 4 - (cfgOff % 4);
  const total = cfgOff + cfg.length;
  appE.offset = appOff; appE.size = app.length; appE.dataCrc = crc16(app);
  cfgE.offset = cfgOff; cfgE.size = cfg.length; cfgE.dataCrc = crc16(cfg);
  head.offset = entryVma;
  head.size = total;
  const specials = template.slice(3).map((e) => e.clone());
  specials[0].offset = vm[0];
  specials[0].size = vm[1];
  specials[1].size = prctSize;
  const area = new Uint8Array(total).fill(0xff);
  area.set(appE.pack(), 0x20);
  area.set(cfgE.pack(), 0x40);
  specials.forEach((e, i) => area.set(e.pack(true), (i + 3) * ENTRY));
  area.set(app, appOff);
  area.set(cfg, cfgOff);
  head.dataCrc = crc16(area.subarray(0x20, total));
  area.set(head.pack(), 0);
  return area;
}

/** bootpkg.installer_area: the installer as an app area for INSTALL_DIR. */
export function installerArea(installBin, template, cfg) {
  const area = buildAppArea(installBin, cfg, template, AREA_VMA + 0x120, VM, VM[0]);
  if (INSTALL_DIR + area.length > STAGE) throw new InstallError("pkg", "Installer area too big.");
  return area;
}

/** bootpkg.stage: staging header + the bootloader's app area (plaintext). */
export function stageBlob(bootArea, eraseEnd) {
  const head = readDir(bootArea)[0];
  if (head.offset !== AREA_VMA + 0x120 || crc16(bootArea.subarray(0x20, head.size)) !== head.dataCrc)
    throw new InstallError("pkg", "The bootloader file is not a bootloader area for 0x1000.");
  if (bootArea.length > eraseEnd - DEST) throw new InstallError("pkg", "The bootloader does not fit where it goes.");
  const hdr = new Uint8Array(32);
  [STAGE_MAGIC, 1, PAYLOAD_OFF, bootArea.length, crc32(bootArea), DEST, eraseEnd].forEach((v, i) => put32(hdr, i * 4, v));
  put32(hdr, 28, crc32(hdr.subarray(0, 28)));
  const blob = new Uint8Array(PAYLOAD_OFF + bootArea.length).fill(0xff);
  blob.set(hdr, 0);
  blob.set(bootArea, PAYLOAD_OFF);
  if (STAGE + blob.length > STAGE_END) throw new InstallError("pkg", "Staging area too big.");
  return blob;
}

// ------------------------------------------------------------------------------ SINCO link

export function makePacket(cmd, payload = new Uint8Array(0)) {
  const n = payload.length;
  let sum = 0;
  for (const b of payload) sum += b;
  const p = new Uint8Array(7 + n);
  p.set([0x00, 0x59, cmd, n & 0xff, (n >> 8) & 0xff, (n >> 16) & 0xff], 0);
  p.set(payload, 6);
  p[6 + n] = ~sum & 0xff;
  return p;
}

export function pack7(data) {
  const out = [0xf0];
  let acc = 0, bits = 0;
  for (const b of data) {
    acc |= b << bits;
    bits += 8;
    while (bits >= 7) { out.push(acc & 0x7f); acc >>= 7; bits -= 7; }
  }
  if (bits) out.push(acc & 0x7f);
  out.push(0xf7);
  return Uint8Array.from(out);
}

export function unpack7(sysex) {
  const body = sysex[0] === 0xf0 ? sysex.subarray(1, sysex.length - 1) : sysex;
  const out = [];
  let acc = 0, bits = 0;
  for (const b of body) {
    acc |= (b & 0x7f) << bits;
    bits += 7;
    while (bits >= 8) { out.push(acc & 0xff); acc >>= 8; bits -= 8; }
  }
  return Uint8Array.from(out);
}

export function parsePacket(p) {
  if (p.length < 7 || p[0] !== 0x00 || p[1] !== 0x59) return null;
  const n = p[3] | (p[4] << 8) | (p[5] << 16);
  const payload = p.subarray(6, 6 + n);
  let sum = 0;
  for (const b of payload) sum += b;
  return { cmd: p[2], body: payload, ok: p.length > 6 + n && p[6 + n] === (~sum & 0xff) };
}

const delay = (ms) => new Promise((r) => setTimeout(r, ms));

/** One SINCO port: `input`/`output` are Web MIDI ports (or anything with the same shape). */
export class Sinco {
  constructor(input, output) {
    this.input = input;
    this.output = output;
    this.queue = [];
    this.waiter = null;
    this.onmsg = (ev) => {
      const d = ev.data;
      if (d[0] !== 0xf0) return;
      const r = parsePacket(unpack7(d));
      if (!r) return;
      if (this.waiter) { const w = this.waiter; this.waiter = null; w(r); } else this.queue.push(r);
    };
    input.addEventListener("midimessage", this.onmsg);
  }
  close() { this.input.removeEventListener("midimessage", this.onmsg); }
  drain() { this.queue.length = 0; }
  send(cmd, payload) { this.output.send(pack7(makePacket(cmd, payload))); }
  recv(ms) {
    if (this.queue.length) return Promise.resolve(this.queue.shift());
    return new Promise((resolve) => {
      const t = setTimeout(() => { this.waiter = null; resolve(null); }, ms);
      this.waiter = (r) => { clearTimeout(t); resolve(r); };
    });
  }
  async query() {
    this.drain();
    this.send(0x11, new Uint8Array(0));
    const r = await this.recv(1000);
    if (!r || r.cmd !== 0x11) return null;
    let end = r.body.indexOf(0);
    return new TextDecoder().decode(r.body.subarray(0, end < 0 ? r.body.length : end));
  }
  async readChunk(addr, n) {
    const p = new Uint8Array(8);
    put32(p, 1, addr);
    p[5] = n & 0xff; p[6] = (n >> 8) & 0xff; p[7] = (n >> 16) & 0xff;
    for (let tries = 0; tries < 3; tries++) {
      this.drain();
      this.send(0x23, p);
      const r = await this.recv(1000);
      if (!r) continue;
      if (r.cmd !== 0x23) throw new InstallError("refused", `The Mixer refused to read flash at 0x${addr.toString(16)}.`);
      const b = r.body;
      const rlen = b[5] | (b[6] << 8) | (b[7] << 16);
      if (r.ok && b[0] === 0 && u32(b, 1) === addr && rlen === n && b.length === 8 + n) return b.slice(8);
      await delay(50);
    }
    throw new InstallError("noreply", `No valid answer reading flash at 0x${addr.toString(16)}.`);
  }
  async read(addr, n) {
    const out = new Uint8Array(n);
    for (let o = 0; o < n; o += READ) out.set(await this.readChunk(addr + o, Math.min(READ, n - o)), o);
    return out;
  }
  async ack(what) {
    const r = await this.recv(2000);
    if (!r) throw new InstallError("noreply", `No answer to ${what}.`);
    const status = r.body.length ? r.body[0] : 0;
    if (!(r.ok && (r.cmd === 0x00 || r.cmd === 0x21 || r.cmd === 0x22) && status === 0))
      throw new InstallError("refused", `The Mixer refused ${what} (status ${status}).`);
  }
  async erase(addr) {
    const p = new Uint8Array(5);
    put32(p, 1, addr);
    this.drain();
    this.send(0x21, p);
    await this.ack(`erasing 0x${addr.toString(16)}`);
  }
  async writeChunk(addr, data) {
    const p = new Uint8Array(8 + data.length);
    put32(p, 1, addr);
    p[5] = data.length & 0xff; p[6] = (data.length >> 8) & 0xff; p[7] = (data.length >> 16) & 0xff;
    p.set(data, 8);
    this.drain();
    this.send(0x22, p);
    await this.ack(`writing 0x${addr.toString(16)}`);
  }
  /** Erase the sectors, then write in 1 KiB pieces. addr sector aligned. */
  async write(addr, data, progress) {
    for (let a = addr; a < addr + data.length; a += SECTOR) await this.erase(a);
    for (let o = 0; o < data.length; o += CHUNK) {
      await this.writeChunk(addr + o, data.subarray(o, o + CHUNK));
      if (progress) progress(Math.min(o + CHUNK, data.length));
    }
  }
}

/**
 * Find the stock firmware's service port and open a link on it: the port whose name says
 * "Private" first (macOS and Linux name the mixer's ports), then any other port of the
 * mixer (Windows may name them differently). Returns { link, name } or null.
 */
export async function findStock(access) {
  const pad = (p) => /sinco|smc-mixer|smc mixer/i.test(p.name || "") && !/drone|dueler|open fw/i.test(p.name || "");
  const ins = [...access.inputs.values()].filter(pad);
  ins.sort((a, b) => /private/i.test(b.name) - /private/i.test(a.name));
  for (const input of ins) {
    const outs = [...access.outputs.values()].filter(pad);
    const output = outs.find((o) => o.name === input.name) || (outs.length === 1 ? outs[0] : null);
    if (!output) continue;
    const link = new Sinco(input, output);
    const name = await link.query().catch(() => null);
    if (name && name.startsWith("SMC-Mixer")) return { link, name };
    link.close();
  }
  return null;
}

// ------------------------------------------------------------------------------ the install

/**
 * Prepare the Mixer for the bootloader: everything install_from_stock.py does before the power
 * cycle. `files` = { install, bootArea } (Uint8Array). `step(kind, info)` reports progress.
 * Throws InstallError; on any failure before sector 0 changes, the pad is untouched in effect
 * (free flash only), and a failed sector 0 write is put back.
 */
export async function prepare(link, files, step = () => {}) {
  step("check");
  const name = await link.query();
  if (name === null) throw new InstallError("noreply", "The Mixer does not answer on its service port.");
  if (!name.startsWith("SMC-Mixer")) throw new InstallError("model", `This installer is for the SMC-Mixer; this device reports ${name}.`);

  const K = sector0Keystream();
  const phys = xor(await link.read(0, SECTOR), K);
  const { target: bootDir } = appDirHead(phys);
  if (bootDir !== DEST && bootDir !== INSTALL_DIR)
    throw new InstallError("layout", `Sector 0 boots 0x${bootDir.toString(16)}: not a layout this installer knows.`);

  const template = readDir(await link.read(DEST, 0x120));
  const vmE = template.find((e) => e.name === "VM");
  if (!vmE) throw new InstallError("layout", "No VM entry in the firmware directory: not a layout this installer knows.");
  // The stock directory gives the VM's flash offset; on the mixer it starts where the stock app
  // area ends. Any other layout is one this installer was not made for.
  const vmFlash = vmE.offset;
  if (vmFlash !== ERASE_STOCK)
    throw new InstallError("layout", `The stock firmware keeps its data at 0x${vmFlash.toString(16)}, not 0x24000: not a layout this installer knows.`);
  const cfgE = template[2];
  const cfg = await link.read(DEST + cfgE.offset, cfgE.size);

  const installer = installerArea(files.install, template, cfg);
  const stage = stageBlob(files.bootArea, ERASE_STOCK);
  // The uboot sets the SFC window from the installer's own directory, so its code is always
  // fetched decrypted: store it encrypted. SINCO writes are raw.
  const raw = sfcEncryptAt(installer, INSTALL_DIR);

  const total = raw.length + stage.length;
  step("write", 0);
  await link.write(INSTALL_DIR, raw, (n) => step("write", Math.round((100 * n) / total)));
  await link.write(STAGE, stage, (n) => step("write", Math.round((100 * (raw.length + n)) / total)));
  step("verify");
  // above the stock firmware's VM start the read path is raw: compare directly
  if (!same(await link.read(INSTALL_DIR, raw.length), raw) || !same(await link.read(STAGE, stage.length), stage))
    throw new InstallError("verify", "The written data did not read back correctly. Nothing that matters was changed; try again.");

  step("sector0");
  if (bootDir !== INSTALL_DIR) {
    const next = sector0WithAppDir(phys, INSTALL_DIR);
    await link.write(0, next);
    if (!same(xor(await link.read(0, SECTOR), K), next)) {
      await link.write(0, phys);
      const back = xor(await link.read(0, SECTOR), K);
      if (!same(back, phys))
        throw new InstallError("sector0", "Sector 0 could not be restored. Do not switch the Mixer off; keep this page open and report it.");
      throw new InstallError("verify", "Sector 0 did not read back as written; the original was put back. Try again.");
    }
  }
  return { name, vmFlash };
}
