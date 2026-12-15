// The initial web boot must prepare the embedded EEPROM identity before
// the first firmware instruction. Check reloads through the page API too.
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { createRequire } from 'node:module';
import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';

const root = resolve(import.meta.dirname || new URL('.', import.meta.url).pathname, '..');
const webDir = resolve(process.argv[2] || resolve(root, 'web'));
const fw = resolve(root, 'firmware/2100/NAM-2/v5.84/Nokia 2100 NAM-2 v5.84 A (registered EEPROM).fls');
const wasmRequire = createRequire(import.meta.url);
process.chdir(webDir); // Emscripten's preload package is resolved relative to cwd.
const M = await wasmRequire(resolve(webDir, 'dct3.js'))();
M.FS.writeFile('/fw.fls', new Uint8Array(readFileSync(fw)));

const boot = M.cwrap('dct3_web_boot', 'number', []);
const ramPtr = M.cwrap('dct3_web_ram_ptr', 'number', []);
const eepromOff = M.cwrap('dct3_web_eeprom_off', 'number', []);
const eepromSize = M.cwrap('dct3_web_eeprom_size', 'number', []);
const prepare = M.cwrap('dct3_web_prepare_rom6_identity', 'number', ['number']);
assert.equal(boot(), 0, 'web boot failed');

const base = ramPtr();
const read = (addr, len) => [...M.HEAPU8.subarray(base + addr, base + addr + len)];
// The registered NAM-2 image rotates Store A among 8 KiB sectors.
const live = [];
for (let p = eepromOff(); p < eepromOff() + eepromSize(); p += 0x2000) {
  if (Buffer.from(read(p, 12)).toString('hex') === 'f0f0fff80001454550524f4d') live.push(p);
}
assert.equal(live.length, 1);
assert.deepEqual(read(live[0] + 0x32, 8), [0x49, 0x01, 0x54, 0x20, 0x21, 0x00, 0x01, 0xFF]);
assert.deepEqual(read(live[0] + 0x142, 4), [0x00, 0x00, 0x90, 0xDA]);

// The page calls prepare again after applying local NVRAM overlays. On the
// embedded image this pass must be idempotent rather than rewriting its data.
const off = eepromOff(), size = eepromSize();
const before = M.HEAPU8.slice(base + off, base + off + size);
prepare(0);
assert.deepEqual(M.HEAPU8.subarray(base + off, base + off + size), before,
  'post-overlay preparation mutated an already-prepared EEPROM');
console.log('test_web_identity_bootstrap: initial identity/checksum prepared; repeat preparation is idempotent');

// NSM-3D v6.02 J and NSM-5 v5.40 use different original-identity mirrors.
// The page must prepare the partition it will actually boot, exactly once.
const bootForOverlay = M.cwrap('dct3_web_boot_for_overlay', 'number', []);
for (const file of [
  '8250/NSM-3D/v6.02/Nokia 8250 NSM-3D v6.02 J.fls',
  '5210/NSM-5/v5.40/Nokia 5210 NSM-5 v5.40 A (EEPROM).fls',
]) {
  const image = readFileSync(resolve(root, 'firmware', file));
  M.FS.writeFile('/fw.fls', new Uint8Array(image));
  assert.equal(bootForOverlay(), 0);
  const partition = () => Buffer.from(M.HEAPU8.subarray(ramPtr() + eepromOff(),
    ramPtr() + eepromOff() + eepromSize()));
  const original = image.subarray(-eepromSize());
  assert(partition().equals(original), file + ' wrote the embedded save before the overlay');
  assert.equal(prepare(1), 0);
  assert(partition().equals(original), file + ' ignored opt-out');
  assert(prepare(0) > 0);
  const saved = partition();
  const frame = saved.indexOf(Buffer.from('f0f0fff80001454550524f4d', 'hex'));
  assert(frame >= 0);
  const slot = file.startsWith('8250/') ? 0x13c : 0x15c;
  const start = frame + 0x26 + slot + 8;
  const digits = saved.subarray(start, start+8).map(byte => byte ^ 0x65).toString('hex');
  assert.equal(digits, file.startsWith('8250/') ? '490154208250011f' : '490154205210018f');
  if (file.startsWith('8250/')) {
    // Compare the six Store A records with the digest of the independent
    // FBUS factory UI restore. Check offsets, lengths and checksums as well.
    const records = [];
    let p = saved.findIndex((byte, i) => byte === 48 && saved[i+2] === 0x65 &&
      saved[i+3] === 0x0c && original[i] === 0xff);
    assert(p >= 0, 'no appended 0755 record');
    for (let i = 0; i < 6; ++i, p += 16) {
      assert.equal(saved[p], 48);
      assert.equal(saved.readUInt16BE(p+2), 0x650c + 12*i);
      const sum = saved.subarray(p+2, p+16).reduce((a, b) => a+b, 0);
      assert.equal(saved[p+1], sum & 255);
      records.push(saved.subarray(p+4, p+16));
    }
    assert.equal(createHash('sha256').update(Buffer.concat(records)).digest('hex'),
      '83f0e9a41e24dace4dbfd1a76cef428cd69c7dd981620fe3626320de176dba53');
  }
  assert.equal(bootForOverlay(), 0);
  M.HEAPU8.set(saved, ramPtr() + eepromOff());
  assert.equal(prepare(0), 1);
  assert(partition().equals(saved), file + ' changed on reload');
  console.log('test_web_identity_bootstrap: opt-out and reload passed for ' + file);
}
