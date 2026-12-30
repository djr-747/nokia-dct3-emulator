// Run via tools/safe_run.sh. For the C54x build add --rom5 to exercise
// the earlier 8210 board with its separately supplied program and DROM.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { createRequire } from 'node:module';
import { resolve } from 'node:path';
import { parseArgs } from 'node:util';
import Port from '../web/irda-port.js';
import { installRom5 } from './irda_handsets.mjs';

const { values } = parseArgs({ options: {
  'web-build': { type: 'string', default: 'web' },
  rom5: { type: 'boolean' }
}});
const web = resolve(values['web-build']);
const factory = createRequire(import.meta.url)(resolve(web, 'dct3.js'));
const m = await factory({ locateFile: name => resolve(web, name) });
const late = 'firmware/8210/NSM-3/v5.31/Nokia 8210 NSM-3 v5.31 A.fls';

function boot(path) {
  m.FS.writeFile('/fw.fls', readFileSync(path));
  // The page queries support as soon as the machine is constructed.
  // No EEPROM overlay or network registration is needed for this check.
  assert.equal(m._dct3_web_boot_for_overlay(), 0, path);
}

function unsupported() {
  assert.equal(m._dct3_web_irda_capacity(), 0);
  assert.equal(Port.available(m), false);
  assert.throws(() => Port.open(m), /no supported infrared port/);
  assert.equal(m._dct3_web_irda_open(), 0);
}

boot(late);
assert.ok(Port.available(m));
const first = Port.open(m);
assert.equal(first.baud, 0);
assert.equal(first.write(Uint8Array.of(0xc0)), false);
assert.throws(() => Port.open(m), /attach/);
assert.throws(() => first.write(new Uint8Array(m._dct3_web_irda_capacity() + 1)), RangeError);
m._dct3_web_run_cycles(350000);
assert.equal(m._dct3_web_warm_reset(), 0);
assert.equal(first.baud, 0);
assert.equal(first.read().length, 0);

boot('firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls');
unsupported();
assert.throws(() => first.read(), /closed/);
boot(late);
const second = Port.open(m);
first.close();
assert.equal(second.baud, 0);
assert.throws(() => first.write(Uint8Array.of(1)), /closed/);
console.log('PASS 8210 ROM6 port, warm reset, 3310 and stale handle');

if (values.rom5) {
  // Keep the same model and change only to the earlier board and firmware.
  installRom5(m);
  boot('firmware/8210/NSM-3/v5.21/Nokia 8210 NSM-3 v5.21 A.fls');
  assert.ok(Port.available(m));
  assert.equal(second.read().length, 0);
  assert.equal(second.baud, 0);
  assert.equal(second.write(Uint8Array.of(0xc0)), false);
  m._dct3_web_run_cycles(350000);
  assert.ok(Port.available(m));
  assert.equal(m._dct3_web_warm_reset(), 0);
  assert.equal(second.baud, 0);
  second.close();
  const fresh = Port.open(m);
  assert.throws(() => second.read(), /closed/);
  fresh.close();
  console.log('PASS 8210 ROM5 optical port, warm reset and reattachment');
}
second.close();
