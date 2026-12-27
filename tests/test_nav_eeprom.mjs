// Verify the headless harness against a small synthetic WASM memory.
import assert from 'node:assert/strict';
import { mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { bootModel, overlayEeprom, readIdentityHints, saveEeprom } from '../tools/nav_eeprom.mjs';

const dir = mkdtempSync(join(tmpdir(), 'nav-eeprom-'));
const path = name => join(dir, name);
const input = (bytes, name = 'input') => {
  writeFileSync(path(name), bytes);
  return path(name);
};
const heap = new Uint8Array(512).fill(0xff);
let variant = 0, boots = 0, chip = 0;
const M = {
  HEAPU8: heap,
  cwrap(name) {
    assert.equal(name, 'dct3_web_model');
    return () => chip ? '3210' : variant ? '3315' : '3310';
  },
  _dct3_web_select_nhm5_variant(id) { variant = id; },
  _dct3_web_i2c_eeprom_size: () => chip,
  _dct3_web_i2c_eeprom_ptr: () => 360,
  _dct3_web_i2c_eeprom_writes: () => 2,
  _dct3_web_eeprom_overlay: n => n === 64 ? 160 : 0
};
const C = {
  boot() { ++boots; return 0; },
  eeSize: () => 64, eeOff: () => 128, ramPtr: () => 32,
  eeProg: () => 3, step: () => 0, resetTotal: () => 0
};
try {
  const pins = readIdentityHints(input('{"5110i": 0, "3315": {"serial": 16777215}}'));
  assert.deepEqual({...pins}, {'5110i': 0, '3315': 0xffffff});
  for (const record of ['{"x":1}', '{"3310":-1}', '{"3310":16777216}', '{"3310":"1"}'])
    assert.throws(() => readIdentityHints(input(record)), /Invalid handset/);
  bootModel(M, C, '3315');
  assert.equal(boots, 2);
  assert.equal(variant, 1);
  assert.throws(() => bootModel(M, C, '8210'), /Expected 8210/);
  assert.throws(() => bootModel(M, {...C, boot: () => -1}), /failed/);
  const entire = Buffer.alloc(64, 0x15);
  overlayEeprom(M, C, input(entire));
  const part = Buffer.from([0xf0, 0xf0, 0x44, 0x4d]);
  overlayEeprom(M, C, input(part, 'user 000000BC.fls'));
  part.copy(entire, 60);
  overlayEeprom(M, C, input(part, 'user 00000080.fls'));
  part.copy(entire, 0);
  assert.throws(() => overlayEeprom(M, C, input(part, 'user 000000BF.fls')), /size/);
  assert.throws(() => overlayEeprom(M, C, input(Buffer.alloc(65))), /size/);
  assert.throws(() => overlayEeprom(M, C, input(Buffer.alloc(0))), /size/);
  assert.throws(() => overlayEeprom({...M, _dct3_web_eeprom_overlay: () => 0}, C, input(entire)), /partition/);
  saveEeprom(M, C, path('saved'), 'initial');
  assert.deepEqual(readFileSync(path('saved')), entire);
  assert.equal(heap[159], 0xff);
  assert.equal(heap[224], 0xff);

  chip = 16;
  const bytes = Buffer.alloc(chip, 0xd3);
  assert.throws(() => bootModel(M, C, '3315'), /got 3210/);
  assert.throws(() => overlayEeprom(M, C, input(part)), /size/);
  overlayEeprom(M, C, input(bytes));
  assert.throws(() => saveEeprom(M, C, path('saved'), 'end'), {code: 'EEXIST'});
  assert.deepEqual(readFileSync(path('saved')), entire);
  saveEeprom(M, C, path('chip'), 'end');
  assert.deepEqual(readFileSync(path('chip')), bytes);
  assert.equal(heap[359], 0xff);
  assert.equal(heap[376], 0xff);
  // The WASM model permits only documented legacy prefixes. Retain
  // the rest of the live chip and always export the physical size.
  chip = 8192;
  const nsb = {...M, HEAPU8: new Uint8Array(9000).fill(0xbc),
    _dct3_web_i2c_eeprom_prefix: n => n === 2048 || n === 4096,
    cwrap: () => () => '5190'};
  for (const n of [2048, 4096, 8192]) {
    const data = Buffer.alloc(n, n / 1024);
    overlayEeprom(nsb, C, input(data));
    saveEeprom(nsb, C, path('legacy-' + n), 'initial');
    const out = readFileSync(path('legacy-' + n));
    assert.equal(out.length, chip);
    assert.deepEqual(out.subarray(0, n), data);
    assert.deepEqual(out.subarray(n), Buffer.alloc(chip - n, 0xbc));
  }
  for (const n of [0, 4095, 4097, 8193])
    assert.throws(() => overlayEeprom(nsb, C, input(Buffer.alloc(n))), /size/);
  assert.throws(() => overlayEeprom({...nsb, _dct3_web_i2c_eeprom_prefix: () => 0},
    C, input(Buffer.alloc(4096))), /size/);
  chip = 153;
  assert.throws(() => saveEeprom(M, C, path('invalid'), 'end'), /No valid EEPROM/);
} finally {
  rmSync(dir, {recursive: true, force: true});
}
