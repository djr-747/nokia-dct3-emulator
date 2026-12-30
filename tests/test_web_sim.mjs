#!/usr/bin/env node
// Exercise the shared browser card controller against the built emulator.
// Run with make web-sim-test under tools/safe_run.sh after a web build.
import assert from 'node:assert/strict';
import { randomBytes } from 'node:crypto';
import {execFileSync} from 'node:child_process';
import {existsSync, mkdtempSync, readFileSync, rmSync, writeFileSync} from 'node:fs';
import {createRequire} from 'node:module';
import {tmpdir} from 'node:os';
import {join, resolve} from 'node:path';
import {fileURLToPath} from 'node:url';
import '../web/sim-cards.js';

const root = fileURLToPath(new URL('../', import.meta.url));
const fw = join(root, 'firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls');
const cli = join(root, 'build/sim_card');
const require = createRequire(import.meta.url);
if (!existsSync(fw)) {
  console.log('SKIP WebAssembly SIM test requires pinned 3310 v5.79');
  process.exit(0);
}
const work = mkdtempSync(join(tmpdir(), 'dct3-sim-test-'));
try {
  const web = process.argv[2] ? resolve(process.argv[2]) : join(root, 'web');
  process.chdir(web);
  const mod = await require(join(web, 'dct3.js'))({ rom6IdentityHints: {} });
  mod.FS.writeFile('/fw.fls', readFileSync(fw));
  const sim = globalThis.DCT3SimCards.engine(mod);
  function boot() {
    assert.equal(mod._dct3_web_boot_for_overlay(), 0);
    assert.equal(mod._dct3_web_step(), 0);
  }
  boot();
  const profileImages = {};
  for (const name of ['Default', 'Optus', 'Telstra']) {
    const path = join(work, name + '.d3sim');
    execFileSync(cli, ['new', name, path]);
    const image = new Uint8Array(readFileSync(path));
    profileImages[name] = image;
    sim.create(name);
    assert.equal(sim.profile(), name);
    assert.deepEqual(sim.save(), image, 'Native and WASM profiles differ for ' + name);
    sim.load(image);
    assert.equal(sim.writes(), 0);
    assert.equal(sim.pending(), false);
    assert.equal(sim.present(), true);
  }
  for (const base of ['legacy-raw', 'legacy-boot']) {
    const src = join(root, 'tests/fixtures/sim', base + '.fixture');
    const dst = join(work, base + '.d3sim');
    const old = readFileSync(src);
    sim.load(old);
    execFileSync(cli, ['migrate', src, dst]);
    assert.deepEqual(sim.save(), new Uint8Array(readFileSync(dst)));
    assert.deepEqual(old, readFileSync(src));
    const before = sim.save();
    const corrupt = before.slice();
    corrupt[corrupt.length - 1] ^= 1;
    for (const bad of [old.subarray(0, 25), corrupt, new Uint8Array(65537)]) {
      assert.throws(() => sim.load(bad));
      assert.deepEqual(sim.save(), before);
    }
  }
  sim.load(profileImages.Optus);
  sim.setProvider('Test Optus');
  assert.ok(sim.writes());
  const edited = sim.save();
  assert.notDeepEqual(edited, profileImages.Optus);
  const changed = join(work, 'edited.d3sim');
  writeFileSync(changed, edited);
  assert.match(execFileSync(cli, ['info', changed], {encoding:'utf8'}), /toolkit=Optus/);
  const generation = sim.writes();
  boot();
  assert.equal(sim.writes(), generation, 'Reboot forgot unsaved writes');
  assert.deepEqual(sim.save(), edited, 'Reboot replaced the card');
  mod._dct3_web_run_cycles(216667);
  const step = mod._dct3_web_step();
  assert.ok(step > 0);
  sim.create('Telstra');
  assert.ok(sim.pending() && !sim.present());
  assert.equal(mod._dct3_web_step(), step);
  for (let frame = 0; frame < 20; ++frame) mod._dct3_web_run_cycles(216667);
  assert.ok(!sim.pending() && sim.present());
  assert.equal(sim.profile(), 'Telstra');
  assert.ok(mod._dct3_web_step() > step);
  sim.insert(false);
  assert.ok(!sim.present() && !sim.pending());
  sim.load(edited);
  assert.ok(sim.present() && !sim.pending());
  assert.deepEqual(sim.save(), edited);
  sim.insert(false);
  boot();
  assert.ok(!sim.present());
  sim.insert(true);
  assert.ok(sim.present());
  assert.deepEqual(sim.save(), edited);
  console.log('PASS WASM/native profiles, migration, invalid loads, carrier edits, restart and live tray');

  if (mod._dct3_web_radio_status) {
    const status = mod.cwrap('dct3_web_radio_status', 'string', []);
    const call = mod.cwrap('dct3_web_incoming_call', 'number', ['string']);
    const sms = mod.cwrap('dct3_web_incoming_sms', 'number', ['string', 'string']);
    function until(label, condition, seconds = 15) {
      for (let i = 0; i < seconds * 60; i++) {
        mod._dct3_web_run_cycles(216667);
        assert.equal(mod._dct3_web_reset_total(), 0, label + ' reset');
        assert.equal(mod._dct3_web_powered_off(), 0, label + ' powered off');
        const r = JSON.parse(status());
        if (condition(r)) return r;
      }
      assert.fail(label + ' timed out ' + status());
    }
    // Match the browser order. Boot creates the peer with the retained
    // card, then IndexedDB restores a different card before the first APDU.
    function restore(previous, card) {
      mod.FS.writeFile('/fw.fls', readFileSync(fw));
      assert.equal(mod._dct3_web_boot(), 0);
      assert.equal(sim.profile(), previous);
      sim.load(card);
      assert.ok(sim.present() && !sim.pending(), 'pre-boot restore caused a live tray swap');
      assert.deepEqual(sim.save(), card);
      return until('registration', r => r.registered && r.state === 'ready', 30);
    }
    assert.throws(() => sim.networkCopy('000-XYZ', 'Test'));
    const network = sim.networkCopy('208-01', 'Period SIM');
    assert.deepEqual(sim.save(), edited, 'Changing network altered the original SIM');
    const first = restore('Optus', network);
    assert.equal(first.plmn, '208-01');
    assert.equal(first.home, first.plmn);
    assert.equal(first.provider, 'Period SIM');
    assert.equal(first.cellInfo, 1);
    assert.equal(first.cipherMode, 'A5/1');
    assert.equal(first.authenticated, 1);
    assert.equal(sms('73876', 'Paging test'), 1);
    until('SMS cipher', r => r.state === 'mt-sms' && r.cipherUplink && r.cipherDownlink);
    const delivered = until('incoming SMS', r => !r.queued && r.state === 'ready' && r.progress === 'complete');
    assert.ok(delivered.pages > first.pages && delivered.rach > first.rach && delivered.uplink > first.uplink);

    const second = restore('Default', edited);
    assert.equal(second.plmn, '505-02');
    assert.equal(second.provider, 'Test Optus');
    assert.equal(second.authenticated, 1);
    assert.equal(call('73876'), 1);
    const ring = until('incoming call', r => r.state === 'mt-call' &&
      r.progress === 'handset-response' && r.speech > second.speech);
    assert.ok(ring.pages > second.pages && ring.rach > second.rach && ring.uplink > second.uplink);
    assert.equal(ring.connected, 0);
    assert.equal(ring.cipherUplink, 1);
    assert.equal(ring.cipherDownlink, 1);
    assert.equal(ring.moCall, 0);
    assert.equal(ring.callAudio, 0);
    console.log('PASS stock 3310 authenticated and received A5/1 SMS and call after different SIM restores');
    const setEnv = mod.cwrap('dct3_web_setenv', null, ['string', 'string']);
    setEnv('GSM_BTS_CIPHER', 'A5/0');
    setEnv('GSM_BTS_CBCH', '0');
    assert.equal(JSON.parse(status()).cellInfo, 1, 'live broadcast setting changed');
    assert.equal(JSON.parse(status()).cipherMode, 'A5/1', 'live cipher mode changed');
    const clear = restore('Optus', profileImages.Default);
    assert.equal(clear.plmn, '505-01');
    assert.equal(clear.provider, '');
    assert.equal(clear.cellInfo, 0);
    assert.equal(clear.cipherMode, 'A5/0');
    assert.equal(clear.authenticated, 0);
    assert.equal(call('73876'), 1);
    const clearRing = until('clear call', r => r.speech > clear.speech);
    assert.equal(clearRing.cipherUplink, 0);
    assert.equal(clearRing.cipherDownlink, 0);
    console.log('PASS explicit A5/0 still works on the next boot');

    // Simulate a pair of independent runs with identical offline inputs.
    // Exercise the actual registration and media writer on both boots.
    setEnv('GSM_BTS_CIPHER', 'A5/1');
    setEnv('GSM_BTS_CBCH', '1');
    mod.replayBtsRand = randomBytes(16);
    const copies = [];
    for (let i = 0; i < 2; ++i) {
      const replay = restore(i ? 'Optus' : 'Default', edited);
      assert.equal(replay.authenticated, 1);
      assert.equal(replay.cipherMode, 'A5/1');
      copies.push(sim.save());
    }
    assert.deepEqual(copies[0], copies[1], 'Offline replay changed the saved card');
    assert.notDeepEqual(copies[0], edited, 'Expected the phone to have updated the card');
    const live = status();
    const at = mod._dct3_web_step();
    for (const invalid of [null, new Uint8Array(15), new Uint8Array(17), new Array(16)]) {
      mod.replayBtsRand = invalid;
      assert.equal(mod._dct3_web_boot(), -6);
      assert.equal(mod._dct3_web_step(), at);
      assert.equal(status(), live);
      assert.deepEqual(sim.save(), copies[1]);
    }
    delete mod.replayBtsRand;
    console.log('PASS offline radio replay and invalid inputs');
  }
} finally {
  rmSync(work, {recursive: true, force: true});
}
