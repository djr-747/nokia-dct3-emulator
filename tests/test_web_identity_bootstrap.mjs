// The initial web boot must prepare the embedded EEPROM identity before the
// machine/DSP initialization boundary, just as the native boot path does.
import assert from 'node:assert/strict';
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
assert.deepEqual(read(0x3FC032, 8), [0x49, 0x01, 0x54, 0x20, 0x21, 0x00, 0x01, 0xFF]);
assert.deepEqual(read(0x3FC142, 4), [0x00, 0x00, 0x90, 0xDA]);

// The page calls prepare again after applying local NVRAM overlays. On the
// embedded image this pass must be idempotent rather than rewriting its data.
const off = eepromOff(), size = eepromSize();
const before = M.HEAPU8.slice(base + off, base + off + size);
prepare(0);
assert.deepEqual(M.HEAPU8.subarray(base + off, base + off + size), before,
  'post-overlay preparation mutated an already-prepared EEPROM');
console.log('test_web_identity_bootstrap: initial identity/checksum prepared; repeat preparation is idempotent');
