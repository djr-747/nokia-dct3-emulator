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
const controller = process.env.MU4_MSP430 && readFileSync(process.env.MU4_MSP430);
const mask = process.env.MU4_MASKROM && readFileSync(process.env.MU4_MASKROM);
const boardStatus = mod.cwrap('dct3_web_mu4_status', 'string', []);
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

function checkBoard(firmware, pins) {
  const board = JSON.parse(boardStatus());
  assert.equal(board.firmware, Number(firmware));
  assert.equal(board.jacks, pins);
  assert.equal(board.lineFrames, 0); // an inserted plug alone does not select line-in
  assert.equal(board.resets + board.failed + board.overruns, 0);
  if (firmware) assert.ok(board.rx && board.tx && board.toDSP > 528 && board.fromDSP);
}

function exercise(rev, firmware) {
  boot(fw, true);
  assert.equal(mod._dct3_web_mu4_controller(), Number(firmware));
  assert.equal(mod._dct3_web_mu4_jacks(), 0);
  const before = run(1350);
  assert.equal(before.registered, 1);
  assert.equal(sms('447700900123', 'NPM-5 ' + rev), 1);
  const after = run(1100);
  assert.equal(after.registered, 1);
  assert.equal(after.progress, 'complete');
  assert.ok(after.pages > before.pages && after.uplink > before.uplink);
  const wave = Buffer.from(
    '524946462800000057415645666d7420100000000100020044ac000010b1020004001000' +
    '6461746104000000ff7f0080', 'hex');
  const pcm = mod._malloc(wave.length);
  assert.ok(pcm);
  try {
    mod.HEAPU8.set(wave, pcm);
    assert.equal(mod._dct3_web_mu4_line_wave(pcm, wave.length), 1);
    mod.HEAPU8[pcm + 22] = 1; // mono is invalid here
    assert.equal(mod._dct3_web_mu4_line_wave(pcm, wave.length), 0);
    assert.equal(mod._dct3_web_mu4_jacks(), 0);
  } finally { mod._free(pcm); }
  checkBoard(firmware, 0);
  // Change one contact at a time and give the controller time to scan it.
  let previous = 0;
  for (const pins of [1, 3, 2, 6, 4, 5, 7]) {
    const changed = pins ^ previous;
    const inserted = Number(!!(pins & changed));
    if (changed === 1) mod._dct3_web_set_headset(inserted);
    if (changed === 2) assert.equal(mod._dct3_web_mu4_stereo(inserted), 1);
    if (changed === 4) assert.equal(mod._dct3_web_mu4_line_in(inserted), 1);
    run(6);
    checkBoard(firmware, pins);
    previous = pins;
  }
  assert.equal(mod._dct3_web_warm_reset(), 0);
  assert.equal(attached(), 1);
  assert.equal(mod._dct3_web_mu4_jacks(), 7);
  assert.equal(run(1850).registered, 1);
  checkBoard(firmware, 7);
  assert.equal(mod._dct3_web_get_headset(), 1);
  mod._dct3_web_set_headset(0);
  assert.equal(mod._dct3_web_mu4_stereo(0), 1);
  assert.equal(mod._dct3_web_mu4_line_in(0), 1);
  assert.equal(mod._dct3_web_mu4_line_wave(0, 0), 1);
  assert.equal(mod._dct3_web_mu4_jacks(), 0);
  console.log('5510 ' + rev + (firmware ? ' MSP430' : ' HLE') +
              ' passed registration, paging, SMS, all eight jack states and restart.');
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
  await assert.rejects(install(mod, resident, nand, new Uint8Array(16384)), /U301_MSP430.*verification/);
  await assert.rejects(install(mod, resident, nand, null, new Uint8Array(32768)), /also needs/);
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
  exercise(rev, false);
  if (existsSync(other)) {
    boot(other, false);
    assert.equal(mod._dct3_web_mu4_jacks(), -1);
    assert.equal(mod._dct3_web_mu4_line_in(1), 0);
    assert.equal(mod._dct3_web_mu4_stereo(1), 0);
    assert.equal(JSON.parse(boardStatus()), null);
  }
  boot(fw, true);
  if (controller) {
    assert.equal(await install(mod, resident, nand, controller, mask), rev);
    await assert.rejects(install(mod, resident, nand, controller, new Uint8Array(32768)),
                         /maskrom.*verification/);
    exercise(rev, true);
    assert.equal(await install(mod, resident, nand), rev);
    boot(fw, true);
    assert.equal(mod._dct3_web_mu4_controller(), 0);
  }
}
