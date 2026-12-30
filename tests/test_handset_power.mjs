// Power-key shutdown and battery-backed restart on stock firmware.
// Run under tools/safe_run.sh with TMPDIR on SSD. Example:
// node tests/test_handset_power.mjs --web-build web/hle 6110 6210 7110
// Add --case clock or --case alarm to exercise the stock clock menus.
// Use --case shutdown-alarm for the 5510 alarm during shutdown.
// Use --case service to verify the operator before shutdown and after restart.
// Use --case saved-service to press Power at 13 s and check the saved carrier on restart.
// Supply --replay-bts-rand FILE to repeat an offline network input.
// Use --case startup to check a cold boot with Power held for 600 ms and 3 s.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { mkdirSync, mkdtempSync, readFileSync, rmSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { parseArgs } from 'node:util';
import { installRtcProbe, rtcFrames } from './rtc_probe.mjs';
import { checkPowerSoftkeys } from './handset_softkeys.mjs';
import { fixture, models } from './handset_factory.mjs';
import { clockPlan, checkClock } from './handset_clock.mjs';

const { values, positionals } = parseArgs({ allowPositionals: true, options: {
  'web-build': { type: 'string', default: 'web/hle' },
  'identity-hints': { type: 'string' },
  'replay-bts-rand': { type: 'string' },
  'case': { type: 'string', default: 'power' },
} });
const parent = resolve(process.env.TMPDIR || 'tmp');

// The softkeys are visible before the network name appears.
// Exclude the signal and battery bars from the comparison.
const telstra = ['Telstra', '0900c77d6add659c'];
const network505 = ['505 01', 'e3396d66216625f3'];
const wideTelstra = ['Telstra', '95c3c86d7a85fa06'];
const savedOperators = {
  '2100': wideTelstra,
  '3410': wideTelstra,
  '3395': network505,
  '8290': network505,
  '8890': telstra,
};
const operators = {
  '5110': telstra,
  '5110i': telstra,
  '6110': telstra,
  '5130': ['AUS 01', 'b1d324dee1550eab'],
  '6190': network505,
};

function checkOperator(model, dir, file) {
  const [name, expected] = operators[model] ?? savedOperators[model];
  const wide = model === '2100' || model === '3410';
  const width = wide ? 96 : 84;
  const pgm = readFileSync(join(dir, file));
  const header = wide ? 'P5\n96 65\n255\n' : 'P5\n84 48\n255\n';
  assert.equal(pgm.subarray(0, header.length).toString(), header);
  const hash = createHash('sha256');
  for (let y = 7; y < (wide ? 22 : 16); ++y) {
    const left = header.length + y * width + 10;
    hash.update(pgm.subarray(left, left + width - 20));
  }
  assert.equal(hash.digest('hex').slice(0, 16), expected, model + ' expected ' + name + ' in ' + file);
}

const scenario = values.case;
assert.ok(['power', 'service', 'saved-service', 'startup', 'clock', 'alarm', 'shutdown-alarm'].includes(scenario), 'unknown case ' + scenario);

function keyPlan(model, hold) {
  // Hold Power from cycle zero, before the first CPU instruction.
  if (scenario === 'startup')
    return { initial: 0, keys: ['pwr@' + hold, 'wait@1010', 'wait@120'] };
  if (scenario === 'clock' || scenario === 'alarm' || scenario === 'shutdown-alarm')
    return clockPlan(model, scenario);

  // A further 120 frames after the supply cut advance the RTC by two seconds.
  const power = ['pwr@190', 'wait@490', 'wait@120', 'pwr@100'];
  if (scenario === 'saved-service') {
    // The Power press is part of the 1650 frames after restart. Also
    // sample 3410 at 45 s for its first complete C54x rescan.
    const retry = model === '3410' ? ['wait@1050'] : [];
    return { initial: 780, keys: [...power, 'wait@1550', ...retry, 'menu'] };
  }
  if (scenario === 'service') {
    // Let the first registration finish and the phone save its own carrier.
    const keys = ['wait@190', 'wait@120', ...power, 'wait@1010', 'wait@120', 'menu'];
    return { initial: 780, keys };
  }
  // Use Power as the first key. An interrupted registration can require a full scan.
  const initial = model === '5510' ? 1460 : 780;
  const settle = Object.hasOwn(operators, model) ? 1010 : model === '5510' ? 1460 : 820;
  return { initial, keys: [...power, 'wait@' + settle, 'menu'] };
}

function checkSavedService(model, dir, frames, log) {
  const retry = model === '3410' && /^\[dspb\] DSP backend = C54x\b/m.test(log);
  assert.notEqual(frames[0].registered, -1, 'web module lacks the registration query');
  assert.equal(frames[0].registered, 1, 'no service before shutdown');
  checkOperator(model, dir, '00_boot.pgm');
  const frameNumber = i => Math.round(frames[i].cycles * 60 / 13_000_000);
  assert.equal(frameNumber(5), 1650, '27.5 s checkpoint');
  if (!retry) {
    assert.equal(frames[5].registered, 1, 'no service by 27.5 s');
    checkOperator(model, dir, '05_wait@1550.pgm');
  }
  if (model === '3410') {
    assert.equal(frameNumber(6), 2700, '45 s checkpoint');
    assert.equal(frames[6].registered, 1, 'no service at 45 s');
    checkOperator(model, dir, '06_wait@1050.pgm');
  }
  assert.match(log, /^\[rtc-network-start\] 0$/m, 'registration survived the reset');
  assert.equal(frames.at(-1).registered, 1, 'lost service opening Menu');
}

function replay(model, dir, hold) {
  const { flash, eeprom, mu4 } = fixture(model);
  const service = scenario === 'service';
  const saved = scenario === 'saved-service';
  if (saved) assert.ok(Object.hasOwn(savedOperators, model), 'no saved-carrier case for ' + model);
  if (service || scenario === 'startup')
    assert.ok(Object.hasOwn(operators, model), 'no operator recorded for ' + model);
  const { initial, keys } = keyPlan(model, hold);
  installRtcProbe(dir, resolve(values['web-build']));
  const log = join(dir, 'nav.log');
  const args = ['tools/nav.mjs', flash, '--model', model, '--eeprom', eeprom,
    '--sim', '1', '--web-build', dir, '--out', dir, '--env', 'CCLOG=1',
    '--settle', String(initial), '--per', '55',
    '--env', 'RTC_SYSTEM_TIME=1', '--env', 'RTC_SYSTEM_TIME_SECONDS=45296'];
  if (mu4)
    args.push('--mu4', mu4.dir, '--mu4-msp430', mu4.controller, '--mu4-maskrom', mu4.mask);
  if (values['replay-bts-rand']) args.push('--replay-bts-rand', values['replay-bts-rand']);
  if (values['identity-hints']) args.push('--identity-hints', values['identity-hints']);
  const result = spawnSync('tools/cap.sh', ['-m', '8', log, '--', process.execPath,
    ...args, '--', ...keys], {
      timeout: 420000, env: { ...process.env, TMPDIR: dir, SIM_OUT: join(dir, 'sim.bin') },
    });
  if (result.error) throw result.error;
  const output = readFileSync(log, 'utf8');
  assert.equal(result.status, 0, output.slice(-800));
  const summaries = output.match(/^.*RESET-SUMMARY.*$/gmi) ?? [];
  if (scenario === 'shutdown-alarm') {
    assert.equal(summaries.length, 1);
    assert.match(summaries[0], /reason-14 \(reason 14\).*\[total=1 recovered=0\]$/);
  } else assert.deepEqual(summaries, []);
  const faults = output.match(/^.*(?:execution stopped|off=1.*SPIN|\[hle-dsp-v2\].*unmodeled).*$/gmi);
  assert.equal(faults, null, faults?.[0]);
  assert.ok(/^\[rtc-cold\] 45296 0$/m.test(output), 'fixed RTC at cold start');
  const frames = rtcFrames(output);
  assert.equal(frames.length, keys.length + 1);
  const starts = Array.from(output.matchAll(/^\[rtc-start\] (\d+) (\d+) (\d+)$/gm),
    m => ({ clock: +m[1], step: +m[2], lines: +m[3] }));
  if (scenario === 'startup') {
    assert.deepEqual(frames.map(f => f.off), [0, 0, 0, 0]);
    assert.equal(frames[0].step, 0);
    assert.ok(frames[1].step > 0);
    assert.equal(starts.length, 0);
    checkOperator(model, dir, '02_wait@1010.pgm');
    checkOperator(model, dir, '03_wait@120.pgm');
    console.log('PASS', model, 'Power held for', hold, 'frames at startup,', operators[model][0]);
    return;
  }
  const early = scenario === 'power' && Object.hasOwn(operators, model);
  if (saved) {
    checkSavedService(model, dir, frames, output);
  } else if (service) {
    assert.deepEqual(frames.slice(0, 3).map(f => f.off), [0, 0, 0]);
    checkOperator(model, dir, '01_wait@190.pgm');
    checkOperator(model, dir, '02_wait@120.pgm');
    checkOperator(model, dir, '07_wait@1010.pgm');
    checkOperator(model, dir, '08_wait@120.pgm');
  } else if (early) {
    checkOperator(model, dir, '05_' + keys[4] + '.pgm');
  } else if (scenario !== 'power') {
    return checkClock(model, scenario, dir, keys, frames, starts, output);
  }
  const [boot, , cut, parked, on] = service ? frames.slice(2) : frames;
  const ready = frames.at(-2);
  const menu = frames.at(-1);
  assert.deepEqual([boot.off, cut.off, parked.off, on.off, ready.off, menu.off],
                   [0, 1, 1, 0, 0, 0], model + ' power state');
  assert.equal(parked.step, cut.step, 'ARM stopped');
  assert.equal(parked.clock, cut.clock + 2, 'RTC continued on battery');
  // Check the handoff and the running clock through the whole second boot.
  assert.equal(starts.length, 1);
  assert.deepEqual([starts[0].clock, starts[0].step], [parked.clock, 0], 'retained time at power-on');
  assert.ok(on.step > 0 && ready.step > on.step && menu.step > ready.step, 'CPU resumed');
  const screen = num => readFileSync(join(dir, String(num).padStart(2, '0') + '_' + keys[num - 1] + '.pgm'));
  checkPowerSoftkeys(model, readFileSync(join(dir, '00_boot.pgm')),
                     screen(keys.length - 1), screen(keys.length));
  const after = output.slice(output.indexOf('[rtc-start]'));
  const writes = [...after.matchAll(/WR  reg(0[789ABC]) = (\w\w)/g)].map(m => m[1] + '=' + m[2]);
  // Only these factory settings initialise HH:MM to 00:00 on cold start.
  // They preserve the 56 seconds seeded before the first instruction.
  const setMidnight = ['6110', '6130', '6150', '6210', '6250', '7110'].includes(model);
  const cold = output.slice(0, output.indexOf('[rtc-probe]'));
  const later = output.slice(output.indexOf('[rtc-probe]'));
  assert.equal(/WR  reg0C = 80/.test(cold), setMidnight, 'factory clock load');
  assert.doesNotMatch(later, /WR  reg0C = [89A-F]/, 'unexpected clock load');
  const seed = setMidnight ? 56 : 45296;
  let previousBoot = 0;
  for (const frame of frames) {
    if (frame === on) previousBoot = cut.cycles;
    const cycles = frame.cycles + frame.parkedCycles + previousBoot;
    const expected = seed + Math.floor(cycles / 13_000_000);
    assert.equal(frame.clock, expected, `${model} RTC at step ${frame.step} after ${cycles} cycles`);
  }
  const signal = saved ? savedOperators[model][0] + ' rejoined, RTC' :
    service ? operators[model][0] + ' twice, RTC' :
    early ? operators[model][0] + ' after restart, RTC' : 'RTC';
  console.log('PASS', model, signal, cut.clock, '->', parked.clock, 'at step 0, Menu after restart,',
              'clock', ready.clock, 'initial writes', writes.slice(0, 6).join(' '));
}

mkdirSync(parent, { recursive: true });
const defaults = scenario === 'saved-service' ? savedOperators :
  scenario === 'service' || scenario === 'startup' ? operators : models;
const roster = scenario === 'shutdown-alarm' ? ['5510'] : Object.keys(defaults);
for (const model of positionals.length ? positionals : roster) {
  if (model === '3390') {
    console.log('SKIP 3390 factory fixture does not reach standby');
    continue;
  }
  // Release timing can move the initial receiver calibration by a GSM frame.
  for (const hold of scenario === 'startup' ? [36, 180] : [0]) {
    const dir = mkdtempSync(join(parent, 'handset-power-'));
    try {
      replay(model, dir, hold);
    } finally {
      rmSync(dir, { recursive: true, force: true });
    }
  }
}
