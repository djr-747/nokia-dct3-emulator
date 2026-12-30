// Replay the same clock menu as test_handset_power.mjs on native builds.
// Run through tools/safe_run.sh, with TMPDIR on SSD. Examples
// node tests/test_native_handset_alarm.mjs 6150 5510
// node tests/test_native_handset_alarm.mjs --sdl --c54x 6150
// node tests/test_native_handset_alarm.mjs --case shutdown-alarm --c54x 5510
// Omit model names to run the full set of factory images that reach standby.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { parseArgs } from 'node:util';
import { fixture, models } from './handset_factory.mjs';
import { checkAlarm, checkShutdownAlarm, clockPlan } from './handset_clock.mjs';

const { values, positionals } = parseArgs({ allowPositionals: true, options: {
  trace: { type: 'string' }, c54x: { type: 'boolean' }, sdl: { type: 'boolean' },
  'replay-bts-rand': { type: 'string' }, case: { type: 'string', default: 'alarm' },
} });
const { sdl, c54x, case: scenario } = values;
const overlap = scenario === 'shutdown-alarm';
assert.ok(overlap || scenario === 'alarm', 'unknown case ' + scenario);
const binary = values.trace ?? 'build/dct3_boot_trace' + (sdl ? '_gui' : '');
const parent = resolve(process.env.TMPDIR || 'tmp');

// Match the web driver's 60 Hz frames and 55-frame spacing. Only
// KEYSEQ holds the Power contact. No menu keys follow shutdown.
function inputs(model) {
  const { initial, keys } = clockPlan(model, scenario);
  const perFrame = Math.ceil(13000000 / 60);
  const replay = [];
  let frame = initial;
  for (const entry of keys) {
    const [key, count = '55'] = entry.split('@');
    const cycle = frame * perFrame;
    if (key === 'pwr') {
      // On NAM-1 a long press can outlast the entire shutdown.
      const hold = model === '3610' ? 120 : Number(count);
      return { replay, power: 'pwr@' + cycle + ':' + hold * perFrame };
    }
    if (key !== 'wait') replay.push({ key, cycle });
    frame += Number(count);
  }
  assert.fail('missing Power event');
}

function check(model, replay, output, pgm) {
  assert.match(output, c54x ? /DSP backend = C54x/ : /DSP backend = event-driven cold loader/);
  if (model === '5510') assert.match(output, /\[mu4\] U301 MSP430F135, U101 mask ROM/);
  assert.doesNotMatch(output, /watchdog expired|\[hle-dsp-v2\].*unmodeled/i);
  if (!overlap) assert.doesNotMatch(output, /\[reset\] CATCH/);
  const parts = output.split('RTC_WAKE: ');
  assert.equal(parts.length, overlap ? 1 : 2, 'RTC start count');
  const [before, wake] = parts;
  assert.deepEqual(Array.from(before.matchAll(/^REPLAY: key DOWN (\S+)/gm), m => m[1]),
                   replay.map(e => e.key), 'clock and alarm keys');
  assert.equal(before.match(/^REPLAY: key UP /gm)?.length, replay.length, 'all menu keys up');
  assert.equal(before.match(/\[keyseq\] RELEASE/g)?.length, 1, 'one Power release');
  assert.equal(before.match(/\[keyseq\] PRESS/g)?.length, 1, 'one Power press');
  let offset = -1;
  for (const event of ['WR  reg0B = 2B', 'WR  reg0C = 87', 'WR  reg0B = 2C',
                       'WR  reg0C = 07', '[keyseq] PRESS PWR', '[keyseq] RELEASE',
                       overlap ? 'ACK reg0E &= ~A0' : 'WR  reg05 = 00']) {
    offset = before.indexOf(event, offset + 1);
    assert.notEqual(offset, -1, model + ' missing or out of order ' + event);
  }
  assert.match(overlap ? output : wake, sdl ? /=== stopped: GUIQUITAT reached/ : /=== stopped: budget reached/);
  if (overlap) return checkShutdownAlarm(output, '[keyseq] RELEASE', pgm);
  assert.doesNotMatch(wake, /REPLAY: key |\[keyseq\] (PRESS|RELEASE)|WR  reg05 = 00/);
  assert.equal(before.match(/WR  reg05 = 00/g)?.length, 1, 'single supply cut');
  const start = wake.match(/^seconds=(\d+) int=0x([0-9A-F]{2}) power-key=0\r?\n/);
  assert.ok(start, 'alarm with power key released');
  assert.equal(wake.match(/RD  reg0E -> ([0-9A-F]{2})/)?.[1], start[2], 'firmware read of CCONT status');
  if (sdl) assert.match(before, /=== GUI: warm reboot \(RTC\)/);
  checkAlarm(model, { clock: Number(start[1]), lines: parseInt(start[2], 16) }, wake, pgm);
}

function run(model, dir) {
  const { flash, eeprom, mu4 } = fixture(model);
  const { replay, power } = inputs(model);
  // SDL counts instructions from the most recent power-up. The
  // headless budget covers the initial boot as well as the alarm.
  // A software restart leaves the budget running on both.
  const budget = overlap ? '386000000' : sdl ? '260000000' : '345000000';
  const env = {
    PATH: process.env.PATH, HOME: dir, TMPDIR: dir, LC_ALL: 'C',
    MODEL: model, EEPROM: eeprom, SIM_OUT: join(dir, 'sim'), EE5110SAVE: join(dir, 'chip.bin'),
    LCDOUT: join(dir, 'lcd.pgm'), REPLAY: join(dir, 'keys.json'), KEYSEQ: power,
    RTC_SYSTEM_TIME: '1', RTC_SYSTEM_TIME_SECONDS: '45296', CCLOG: '1', GSM_LINK: '0',
  };
  writeFileSync(env.REPLAY, JSON.stringify(replay));
  if (values['replay-bts-rand']) env.REPLAY_BTS_RAND = values['replay-bts-rand'];
  if (mu4) Object.assign(env, {
    MU4_DIR: mu4.dir, MU4_MSP430: mu4.controller, MU4_MASKROM: mu4.mask,
  });
  if (c54x) Object.assign(env, { DSP54_COSIM: '1', DSP54_EXEC: 'inline' });
  else env.HLE_COLD_BOOT = '1';
  if (sdl) Object.assign(env, {
    GUI: '1', GUICOSIM: c54x ? '1' : '0', GUIQUITAT: budget, GUIREALTIME: '0',
    GUIVSYNC: '0', GUIAUDIO: '0', GUI_RENDERER: 'software',
    SDL_VIDEODRIVER: 'dummy', SDL_AUDIODRIVER: 'dummy',
  });
  const log = join(dir, 'trace.log');
  const result = spawnSync('tools/cap.sh', ['-m', '8', log, '--', binary, flash, budget],
                           { env, timeout: 420000, killSignal: 'SIGKILL' });
  if (result.error) throw result.error;
  const output = readFileSync(log, 'utf8');
  assert.equal(result.status, 0, output.slice(-800));
  check(model, replay, output, readFileSync(env.LCDOUT));
  console.log('PASS', model, sdl ? 'SDL' : 'headless', c54x ? 'C54x' : 'HLE v2', '07:44', scenario);
}

mkdirSync(parent, { recursive: true });
const defaults = overlap ? ['5510'] : Object.keys(models);
for (const model of positionals.length ? positionals : defaults) {
  if (model === '3390') {
    console.log('SKIP 3390 factory fixture does not reach standby');
    continue;
  }
  const dir = mkdtempSync(join(parent, 'native-alarm-'));
  try {
    run(model, dir);
  } finally {
    rmSync(dir, { recursive: true, force: true });
  }
}
