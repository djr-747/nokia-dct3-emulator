// Optional stock NPM-5 v3.50 and MU4 browser test. Run after a web-hle build.
import assert from 'node:assert/strict';
import { existsSync, readFileSync } from 'node:fs';
import { createRequire } from 'node:module';
import { resolve } from 'node:path';
import '../web/mu4.js';
import './test_web_music.mjs';

const root = 'firmware/5510/NPM-5';
const fw = root + '/v3.50/Nokia 5510 NPM-5 v3.50 A.fls';
const other = 'firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls';
const require = createRequire(import.meta.url);
const factory = require(resolve(process.argv[2] || 'web', 'dct3.js'));
const mod = await factory();
const attached = mod._dct3_web_mu4_attached;
const install = globalThis.DCT3Mu4.install;
const status = mod.cwrap('dct3_web_radio_status', 'string', []);
const sms = mod.cwrap('dct3_web_incoming_sms', 'number', ['string', 'string']);
function run(frames) {
  for (let i = 0; i < frames; i++) mod._dct3_web_run_cycles(216667);
  assert.equal(mod._dct3_web_powered_off(), 0);
  assert.equal(mod._dct3_web_reset_total(), 0);
  return JSON.parse(status());
}
function boot(image, expectBoard) {
  mod.FS.writeFile('/fw.fls', readFileSync(image));
  assert.equal(mod._dct3_web_boot(), 0);
  assert.equal(attached(), Number(expectBoard));
}

assert.equal(attached(), 0);
await assert.rejects(install(mod, new Uint8Array(1), new Uint8Array(1)), /ResidentBoot/);
await assert.rejects(install(mod, new Uint8Array(21578), new Uint8Array(953344)), /failed verification/);
const revisions = ['R060', 'R061'].filter(rev =>
  ['ResidentBoot.bin', 'FactoryNAND.pages.bin'].every(name => existsSync(root + '/dsp/mu4/' + rev + '/' + name)));
if (!existsSync(fw) || !revisions.length) {
  console.log('5510 invalid images rejected. Stock boot skipped, supply local NPM-5 and MU4 files.');
  process.exit(0);
}
for (const rev of revisions) {
  const dir = root + '/dsp/mu4/' + rev;
  const resident = readFileSync(dir + '/ResidentBoot.bin');
  const nand = readFileSync(dir + '/FactoryNAND.pages.bin');
  assert.equal(await install(mod, resident, nand), rev);
  const bad = Buffer.from(nand);
  bad[bad.length - 1] ^= 1;
  await assert.rejects(install(mod, resident, bad), /FactoryNAND.*failed verification/);
  // Exercise the WASM check independently. Rejection must retain the good pair.
  const p = mod._malloc(resident.length + bad.length);
  assert.ok(p);
  try {
    mod.HEAPU8.set(resident, p);
    mod.HEAPU8.set(bad, p + resident.length);
    assert.equal(mod._dct3_web_mu4_install(p, resident.length, p + resident.length, bad.length), 0);
  } finally {
    mod._free(p);
  }
  boot(fw, true);
  const before = run(1350);
  assert.equal(before.registered, 1);
  assert.equal(sms('447700900123', 'NPM-5 ' + rev), 1);
  const after = run(1100);
  assert.equal(after.registered, 1);
  assert.equal(after.progress, 'complete');
  assert.ok(after.pages > before.pages && after.uplink > before.uplink);
  assert.equal(mod._dct3_web_warm_reset(), 0);
  assert.equal(attached(), 1);
  assert.equal(run(1850).registered, 1);
  if (existsSync(other)) boot(other, false);
  boot(fw, true);
  console.log('5510 ' + rev + ' passed digest rejection, registration, paging, SMS and restart.');
}
