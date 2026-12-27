// The nav harness uses the same two persistent memories as the mobile runner.
// A chip image is its actual device length, never the capacity of the host buffer.
import { readFileSync, writeFileSync } from 'node:fs';
import { basename } from 'node:path';

export function readIdentityHints(path) {
  const pins = JSON.parse(readFileSync(path, 'utf8'));
  const hints = Object.create(null);
  for (const [id, record] of Object.entries(pins)) {
    const serial = record?.serial ?? record;
    if (!/^\d{4}i?$/.test(id) || !Number.isInteger(serial) || serial < 0 || serial > 0xffffff)
      throw new Error('Invalid handset serial hint for ' + id);
    hints[id] = serial;
  }
  return hints; // The normal identity service validates every hint against the actual image.
}

export function bootModel(M, C, expected) {
  if (C.boot() !== 0) throw new Error('Handset boot failed.');
  if (!expected) return;
  const model = M.cwrap('dct3_web_model', 'string', []);
  if (expected === '3315' && model() === '3310' && M._dct3_web_select_nhm5_variant) {
    // The shared file must first be recognised as NHM-5. No cycles have run yet.
    M._dct3_web_select_nhm5_variant(1);
    if (C.boot() !== 0) throw new Error('Could not select the 3315 variant.');
  }
  if (model() !== expected) throw new Error('Expected ' + expected + ', got ' + model());
}

function storage(M, C) {
  const chip = M._dct3_web_i2c_eeprom_size?.() || 0;
  const size = chip || C.eeSize();
  const base = chip ? 0 : C.eeOff();
  const ptr = chip ? M._dct3_web_i2c_eeprom_ptr() : C.ramPtr() + base;
  if (!size || !ptr || (!chip && !base) || ptr + size > M.HEAPU8.length)
    throw new Error('No valid EEPROM storage for this handset.');
  return {chip, size, base, ptr};
}

export function overlayEeprom(M, C, path) {
  const {chip, size, base, ptr} = storage(M, C);
  const bytes = readFileSync(path);
  // Some original flash partitions are shorter than the window. Honour their
  // f0f0 framing and the named base, including when no base is given.
  let dst = base;
  if (!chip && bytes[0] === 0xf0 && bytes[1] === 0xf0 && bytes.length < size) {
    for (const token of basename(path).match(/[0-9a-fA-F]{8}/g) || []) {
      const address = parseInt(token, 16);
      if (address >= base && address < base + size) { dst = address; break; }
    }
  }
  if (!bytes.length || dst - base + bytes.length > size ||
      (chip && bytes.length !== size && !M._dct3_web_i2c_eeprom_prefix?.(bytes.length)))
    throw new Error('EEPROM size does not match the handset.');
  const dest = !chip && M._dct3_web_eeprom_overlay && bytes.length === size
    ? M._dct3_web_eeprom_overlay(size) : ptr + (dst - base);
  if (!dest) throw new Error('Invalid boot EEPROM partition.');
  M.HEAPU8.set(bytes, dest);
  const location = chip ? 'I2C' : '@0x' + dst.toString(16);
  console.log('eeprom overlay:', bytes.length + 'B', location, '(base 0x' + base.toString(16) + ', win 0x' + size.toString(16) + ')');
}

export function saveEeprom(M, C, path, phase) {
  const {chip, size, ptr} = storage(M, C);
  const writes = chip ? M._dct3_web_i2c_eeprom_writes() : C.eeProg();
  const model = M.cwrap('dct3_web_model', 'string', [])();
  const image = M.HEAPU8.slice(ptr, ptr + size);
  writeFileSync(path, image, {flag: 'wx', mode: 0o600});
  console.log('NAV-EEPROM', JSON.stringify({phase, model, size, writes,
    storage: chip ? 'i2c' : 'flash', step: C.step(), resets: C.resetTotal()}));
}
