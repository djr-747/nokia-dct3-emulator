// Use tools/safe_run.sh with a stock image and fresh SIM. Set --model
// to replay another handset's round trip in the same WebAssembly build.
// --rom5 loads the local program and data ROM on C54x. Use --stock for
// a release that needs its own settings instead of the factory partition.
// --cell ARFCN:DBM selects a single test cell, for example 1:-84.
// --case save checks only reception and storage on the PhoNet handsets.
// --case roundtrip sends, saves and returns one card. --case split exercises
// the smaller negotiated OBEX packet limit. --case recovery loses the peer,
// waits out the handset timer, then sends again. Use headless or sdl for
// the native PTY and --cosim for C54x there.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { parseArgs } from 'node:util';
import { nativeRoundtrip } from './test_irda_native.mjs';
import { handset, rom5Build, checkTransfer } from './irda_handsets.mjs';
import { recoveryBuild } from './test_irda_recovery.mjs';

const { values } = parseArgs({ options: {
  'web-build': { type: 'string', default: 'web' },
  model: { type: 'string', default: '8210' },
  firmware: { type: 'string' },
  eeprom: { type: 'string' },
  trace: { type: 'string', default: 'build/dct3_boot_trace' },
  gui: { type: 'string', default: 'build/dct3_boot_trace_gui' },
  cosim: { type: 'boolean' },
  rom5: { type: 'boolean' },
  stock: { type: 'boolean' },
  cell: { type: 'string' },
  rom6: { type: 'string' },
  case: { type: 'string', default: 'roundtrip' }
}});
const home = resolve(process.env.TMPDIR || 'tmp');
const card = 'BEGIN:VCARD\r\nVERSION:2.1\r\nN:Ava\r\nTEL:5550100\r\nEND:VCARD\r\n';
const large = 'BEGIN:VCARD\r\nVERSION:2.1\r\nN:Nora\r\nTEL:5550135\r\nNOTE:Test} ' +
              '1234567890'.repeat(23) + '\r\nEND:VCARD\r\n';
const { model } = values;
const phone = handset(model, card, values);
values.firmware ??= phone.firmware;
assert.ok(!values.stock || !values.eeprom, 'Choose stock settings or an EEPROM file');
if (!values.stock) values.eeprom ??= phone.eeprom;
if (values.rom5) {
  assert.ok(['8210', '8290', '8850', '8890'].includes(model), 'No ROM5 replay for this phone');
  values.cell ??= model === '8210' ? '1:-84' : phone.cell;
}
if (values.cell !== undefined) {
  assert.match(values.cell, /^[1-9]\d{0,3}:-?\d{1,3}$/, 'Expected ARFCN:DBM');
  const [arfcn, dbm] = values.cell.split(':').map(Number);
  assert.ok(arfcn <= 1023 && dbm >= -130 && dbm <= 0, 'Invalid test cell');
}

// Compare the text area, excluding the blinking infrared indicator.
function checkText(file, expected, right = 61) {
  const pgm = readFileSync(file);
  const header = 'P5\n84 48\n255\n';
  assert.equal(pgm.length, header.length + 84 * 48);
  assert.equal(pgm.subarray(0, header.length).toString(), header);
  const hash = createHash('sha256');
  for (let y = 7; y < 39; y++) {
    const start = header.length + 84 * y;
    hash.update(pgm.subarray(start + 2, start + right));
  }
  const labels = { df10e4111886: 'Business card received', '367be491842e': 'Ava',
                   f7377e2b86bc: '5550100',
                   c8dd1547700a: 'Business card sent via IR' };
  assert.equal(labels[hash.digest('hex').slice(0, 12)], expected, file);
}

async function replay(name) {
  const native = name === 'headless' || name === 'sdl';
  const recovery = name === 'recovery';
  if (values.rom5) assert.ok(native || name === 'roundtrip', 'ROM5 requires a C54x round trip');
  const save = name === 'save';
  if (save) assert.ok(phone.saveKeys, 'This case requires a PhoNet handset');
  else assert.ok(native || model === '8210' || name === 'roundtrip', 'Unsupported handset for this replay');
  assert.ok(native || recovery || save || ['roundtrip', 'split'].includes(name), 'unknown infrared test');
  mkdirSync(home, { recursive: true });
  const dir = mkdtempSync(join(home, 'irda-' + name + '-'));
  try {
    const output = join(dir, 'peer.log'), input = join(dir, 'contact.vcf');
    const result = join(dir, 'returned.vcf'), split = name === 'split';
    const data = split ? large : card;
    writeFileSync(input, data);
    // Wait 140 guest seconds for the stock receiver to shut down.
    const keys = recovery ? 'menu 9 wait@8400 menu 9 wait@180'
      : split ? 'menu 9 wait@174 wait@180' : save ? phone.saveKeys : phone.keys;
    if (native) {
      await nativeRoundtrip(values, dir, phone, input, result);
      return;
    }
    const rate = split ? 19200 : 115200;
    let build = values['web-build'];
    if (recovery) build = recoveryBuild(dir, build, input);
    if (values.rom5) build = rom5Build(dir, build);
    const peer = recovery ? [] : ['--irda-rate', String(rate), '--irda-send', input];
    if (name === 'roundtrip') peer.push('--irda-receive', result);
    if (values.cell)
      peer.push('--env', 'BTS_ARFCN=' + values.cell.split(':')[0], '--env', 'DSP54_RF_CELLS=' + values.cell);
    if (values.rom5) peer.push('--env', 'MDILOG=1');
    const args = [process.execPath, 'tools/nav.mjs', values.firmware, '--model', model,
      ...(values.eeprom ? ['--eeprom', values.eeprom] : []),
      '--web-build', build, '--sim', '1',
      '--out', dir, '--settle', String(phone.settle), '--per', '55', ...peer, '--', ...keys.split(' ')];
    const run = spawnSync('tools/cap.sh', ['-m', '8', output, '--', ...args],
      { env: { ...process.env, TMPDIR: dir, SIM_OUT: join(dir, 'sim') }, timeout: recovery ? 600000 : 240000 });
    if (run.error) throw run.error;
    const log = readFileSync(output, 'utf8');
    assert.equal(run.status, 0, log.slice(-1350));
    assert.doesNotMatch(log, /RESET-SUMMARY|unmodeled|execution stopped/i);
    if (values.rom5)
      assert.ok(/^\[mdi\] cosim m2d snd op=4C .*data=033200FF .*rom=rom5\b/m.test(log), 'missing ROM5 receiver command');
    if (recovery) {
      const received = /^\[recovery\] received 57 bytes after loss .*$/m.exec(log);
      assert.ok(received, log.slice(-1350));
      checkText(join(dir, '06_wait@180.pgm'), 'Business card received');
      console.log('PASS 8210', received[0]);
      return;
    }
    const frames = checkTransfer(log, model, phone, rate, data.length);
    if (phone.phonet) {
      checkText(join(dir, '03_wait@215.pgm'), 'Business card received');
      checkText(join(dir, '09_wait@160.pgm'), 'Ava');
      checkText(join(dir, '10_menu.pgm'), '5550100', 81);
    }
    if (split) {
      assert.ok(Number(frames[1]) >= 19, 'missing intermediate PUT requests');
      checkText(join(dir, '04_wait@180.pgm'), 'Business card received');
    } else if (!save) {
      assert.equal(readFileSync(result, 'utf8'), phone.returned);
    }
    if (phone.confirmation) checkText(join(dir, phone.confirmation), 'Business card sent via IR');
    if (model === '8210' && !split) {
      assert.ok(Number(frames[2]) >= 35, 'missing phone-initiated transfers');
      checkText(join(dir, '03_wait@172.pgm'), 'Business card received');
      checkText(join(dir, '09_wait@162.pgm'), 'Ava');
      checkText(join(dir, '19_wait@180.pgm'), 'Business card sent via IR');
    }
    const received = phone.phonet ? phone.returned.length : data.length;
    console.log('PASS', model, name, rate, 'bit/s', received, 'bytes to phone',
      name === 'roundtrip' ? phone.returned.length + ' bytes returned' : '', frames[0]);
  } finally {
    rmSync(dir, { recursive: true, force: true });
  }
}

await replay(values.case);
