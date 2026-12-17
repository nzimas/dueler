// Runs the browser installer (js/mixerinstall.js) against a simulated stock SMC-Mixer built from a
// physical flash dump, and compares the resulting flash with an expected image.
//
//   node docs/tests/simulate.mjs <stock-physical-flash.bin> <expected-physical-flash.bin>
//
// The simulation follows docs/flash-layout.md of open-smc-mixer: SINCO reads return the
// CPU view (sector 0 XOR the ENC keystream, 0x1000..VM start SFC-decrypted, raw above), writes
// and erases are raw, at most 1024 bytes per write.
import { readFileSync } from "node:fs";
import * as P from "../js/mixerinstall.js";

const [stockPath, expectedPath] = process.argv.slice(2);
const flash = new Uint8Array(readFileSync(stockPath));
const expected = new Uint8Array(readFileSync(expectedPath));
const VM_START = 0x24000;
const K = P.sector0Keystream();

function view(a, n) {
  const out = flash.slice(a, a + n);
  for (let x = a; x < Math.min(a + n, 0x1000); x++) out[x - a] ^= K[x];
  const lo = Math.max(a, 0x1000), hi = Math.min(a + n, VM_START);
  if (lo < hi) out.set(P.sfcEncryptAt(flash.subarray(lo, hi), lo), lo - a);
  return out;
}

let writes = 0, erases = 0;
class Port extends EventTarget {}
const input = new Port();
const output = {
  send(msg) {
    const r = P.parsePacket(P.unpack7(Uint8Array.from(msg)));
    if (!r || !r.ok) throw new Error("bad packet from installer");
    const b = r.body;
    const addr = b.length >= 5 ? (b[1] | (b[2] << 8) | (b[3] << 16) | (b[4] << 24)) >>> 0 : 0;
    let reply;
    if (r.cmd === 0x11) reply = P.makePacket(0x11, new TextEncoder().encode("SMC-Mixer_011\0\0"));
    else if (r.cmd === 0x23) {
      const n = b[5] | (b[6] << 8) | (b[7] << 16);
      const body = new Uint8Array(8 + n);
      body.set(b.subarray(0, 8), 0);
      body.set(view(addr, n), 8);
      reply = P.makePacket(0x23, body);
    } else if (r.cmd === 0x21) {
      if (addr % 0x1000) throw new Error("unaligned erase");
      flash.fill(0xff, addr, addr + 0x1000); erases++;
      reply = P.makePacket(0x00, Uint8Array.of(0));
    } else if (r.cmd === 0x22) {
      const n = b[5] | (b[6] << 8) | (b[7] << 16);
      if (n > 1024) throw new Error("write over 1024 bytes");
      for (let i = 0; i < n; i++) flash[addr + i] &= b[8 + i];   // NOR: program only clears bits
      writes++;
      reply = P.makePacket(0x00, Uint8Array.of(0));
    } else throw new Error("unexpected command " + r.cmd);
    setTimeout(() => {
      const ev = new Event("midimessage");
      ev.data = P.pack7(reply);
      input.dispatchEvent(ev);
    }, 0);
  },
};

const files = {
  install: new Uint8Array(readFileSync(new URL("../firmware/install.bin", import.meta.url))),
  bootArea: new Uint8Array(readFileSync(new URL("../firmware/boot_area.bin", import.meta.url))),
};
const link = new P.Sinco(input, output);
const res = await P.prepare(link, files, () => {});
link.close();
let diff = 0;
for (let i = 0; i < flash.length; i++) if (flash[i] !== expected[i]) diff++;
console.log(`mixer ${res.name}, VM at 0x${res.vmFlash.toString(16)}; ${erases} erases, ${writes} writes`);
console.log(diff ? `MISMATCH: ${diff} bytes differ from the expected flash` : "flash identical to the expected image");
process.exit(diff ? 1 : 0);
