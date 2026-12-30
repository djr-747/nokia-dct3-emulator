// Stock 3310 NHM-5 v5.79, HLE v2. Run under tools/safe_run.sh with
// --web-build web/hle and, if needed, --identity-hints FILE.
// Default to all WebAssembly cases. Native cases are headless, sdl,
// native-cancel and c54x (inline ROM6 at a fixed 7/2 ratio).
// key-headless stops before the retained alarm. key-headless-ring and
// key-sdl run through the alarm after the same second on battery.
// alarm-first schedules the power key beyond the 07:01 alarm.
// The long replay waits the full six minutes programmed by Snooze.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { parseArgs } from 'node:util';
import { installRtcProbe, rtcFrames } from './rtc_probe.mjs';
import { arm, clock, firmware, readSoftkey } from './rtc_alarm_fixture.mjs';

const { values } = parseArgs({ options: {
  trace: { type: 'string', default: 'build/dct3_boot_trace' },
  gui: { type: 'string', default: 'build/dct3_boot_trace_gui' },
  'web-build': { type: 'string', default: 'web/hle' },
  'identity-hints': { type: 'string' },
  case: { type: 'string', default: 'all' },
} });
const parent = resolve(process.env.TMPDIR || 'tmp');
const web = resolve(values['web-build']);
const cancel = clock + ' menu@90 down menu@170 c c';
const ring = 'wait@1220 wait@180';
const shut = 'pwr@155 wait@300';
const alarmBoot = shut + ' wait@540 wait@260 wait@220 wait@260';
const wake = alarmBoot + ' c@105';
const manualStart = {
  keys: shut + ' pwr@100 wait@400 wait@100 wait@280 wait@400 wait@2500 wait@250',
  acks: ['A0'], off: [21],
  screens: { 24: 'Menu', 25: 'Snooze', 28: 'Snooze' }, silent: [24],
};
const cases = {
  activate: {
    keys: wake + ' menu@180 wait@480 wait@480 wait@300',
    acks: ['A0'], off: [21, 22],
    screens: { 25: 'Snooze', 26: 'Yes', 30: 'Menu' }, silent: [22, 30],
  },
  decline: {
    keys: wake + ' c@180 wait@480 wait@5200',
    acks: ['A0'], off: [21, 22, 28, 29], page: true,
    screens: { 25: 'Snooze', 26: 'Yes' }, silent: [22, 29],
  },
  'off-snooze': {
    keys: alarmBoot + ' menu@110 wait@180 wait@360 wait@1200 wait@18300 wait@480' +
          ' wait@320 wait@200 wait@400 wait@180 c@105 c@180 wait@480 wait@5200',
    acks: ['A0', 'A0'], pair: '07 07', page: true,
    off: [21, 22, 28, 29, 30, 31, 32, 38, 39],
    screens: { 25: 'Snooze', 35: 'Snooze', 36: 'Yes' }, silent: [22, 30, 39],
  },
  inactive: {
    keys: cancel + ' pwr@155 wait@340 wait@5200',
    acks: [], off: [31, 32], screens: { 29: 'Menu' }, silent: [32],
  },
  manual: { ...manualStart, page: true },
  'manual-direct': manualStart,
  'key-wasm': {
    ...manualStart, delay: 1000, off: [],
    keys: manualStart.keys.replace('pwr@100', 'wait@100'),
  },
  cancel: {
    keys: cancel + ' wait@950 wait@220',
    acks: ['20'], screens: { 31: 'Menu' }, silent: [31],
  },
  rearm: {
    keys: ring + ' c@110 wait@115 ' + clock + ' menu@100 0 7 0 2 menu@170 c c wait@2720 wait@160 c@120',
    acks: ['A0', 'A0'], pair: '02 07',
    screens: { 21: 'Snooze', 23: 'Menu', 38: 'Snooze', 39: 'Menu' }, silent: [23],
  },
  snooze: {
    keys: ring + ' menu@110 wait@115 wait@21280 wait@150 c@120',
    acks: ['A0', '20', '20', '20', '20', '20', 'A0'], pair: '07 07',
    screens: { 21: 'Snooze', 23: 'Stop', 25: 'Snooze', 26: 'Menu' }, silent: [23],
  },
};

function softkey(file) {
  const pgm = readFileSync(file);
  const header = 'P5\n84 48\n255\n';
  assert.equal(pgm.length, header.length + 84 * 48);
  assert.equal(pgm.subarray(0, header.length).toString(), header);
  return readSoftkey(pgm.subarray(-84 * 8));
}

function checkPower(log, name, scenario, frames) {
  assert.ok(!/off=1.*SPIN/.test(log), 'parked CPU reported as spinning');
  const starts = Array.from(log.matchAll(/^\[rtc-start\] (.*)$/gm), m => m[1]);
  const keys = Array.from(log.matchAll(/^\[rtc-key\] (\d)$/gm), m => +m[1]);
  const parked = frames.flatMap((f, i) => f.off ? [i] : []);
  assert.deepEqual(parked, scenario.off || [], 'shutdown intervals');
  if (scenario.off) {
    const pressed = name === 'manual' || name === 'manual-direct';
    const manual = pressed || name === 'key-wasm';
    assert.deepEqual(keys, pressed ? [1, 0, 1, 0] : [1, 0], 'power button edges');
    assert.ok(log.indexOf('[rtc-key] 0') < log.indexOf('[rtc-start]') || !starts.length);
    // Starts happen before instruction 1, with INT4/5/7 pending for RTC,
    // and only the ordinary masked second source for a manual boot.
    const expected = manual ? ['25248 0 16'] : name === 'inactive' ? [] : ['25260 0 176'];
    if (name === 'off-snooze') expected.push('25620 0 176');
    assert.deepEqual(starts, expected, 'power-up clock, step and pending lines');
    if (manual) {
      // Check that the reboot exercised the ADC write at the seconds
      // read address while the 07:01 alarm was still armed.
      assert.match(log.slice(log.indexOf('[rtc-start]')), /WR  reg07 = 00/);
      // Sample both sides of the carry even with the replayed power key.
      assert.ok(frames[24].clock >= 25258 && frames[24].clock < 25260);
      assert.ok(frames[25].clock >= 25260 && frames[25].clock < 25264);
    }
    for (const i of parked) {
      if (!frames[i - 1].off) continue;
      assert.equal(frames[i].step, frames[i - 1].step, 'ARM ran while powered down');
      assert.ok(frames[i].clock > frames[i - 1].clock, 'RTC stalled while powered down');
    }
    const last = frames.at(-1);
    if (last.off) {
      const day = log.match(/^\[rtc-day\] (.*)$/m);
      assert.ok(day, 'check next day');
      const [result, seconds, step, off, lines] = day[1].split(' ').map(Number);
      assert.deepEqual([result, seconds, step, off], [0, last.clock + 86400, last.step, 1]);
      assert.equal(lines & 0x80, 0, 'INT7 reasserted on the next day');
    }
  } else {
    assert.deepEqual(keys, []);
    assert.deepEqual(starts, []);
  }
  const resets = log.match(/^RESET-SUMMARY:.+$/gm) || [];
  assert.equal(resets.length, name === 'activate' ? 1 : 0);
  if (name === 'activate')
    assert.match(resets[0], /task1-reboot \(reason 12\).*total=1 recovered=0/);
}

function check(dir, log, name, scenario) {
  const keys = (arm + ' ' + scenario.keys).split(' ');
  const frames = rtcFrames(log);
  assert.equal(frames.length, keys.length + 1, 'one observation per screen');
  checkPower(log, name, scenario, frames);
  const audio = frames.map(f => f.audio);
  const writes = Array.from(log.matchAll(/WR  reg0([BC]) = (\w\w)/g), m => m[1] + m[2]);
  const pairs = [];
  for (let i = 1; i < writes.length; i++) {
    if (writes[i].startsWith('C') && writes[i - 1].startsWith('B'))
      pairs.push(writes[i - 1].slice(1) + ' ' + writes[i].slice(1));
  }
  assert.ok(pairs.includes('01 07'), '07:01 programmed');
  if (scenario.pair) assert.ok(pairs.includes(scenario.pair), 'new alarm programmed');
  assert.equal(pairs.at(-1), '00 1E', 'alarm disabled');
  const acks = Array.from(log.matchAll(/ACK reg0E &= ~([A-F0-9]{2})/g), m => m[1]);
  assert.deepEqual(acks, scenario.acks);
  for (const [i, expected] of Object.entries(scenario.screens)) {
    const label = i.padStart(2, '0') + '_' + keys[i - 1];
    assert.equal(softkey(join(dir, label + '.pgm')), expected, label);
    if (expected === 'Snooze') assert.ok(audio[i] > 0, 'silent alarm at ' + label);
  }
  for (const i of scenario.silent) assert.equal(audio[i], 0, 'unexpected audio at screen ' + i);
  console.log('PASS RTC', name, 'ACK', acks.join(' '), 'audio frames',
              Object.keys(scenario.screens).map(i => i + '=' + audio[i]).join(' '));
}

// The clock view counts completed data bytes. Compare every displayed
// register with the independently logged writes up to that frame.
function clockHistory() {
  mkdirSync(parent, { recursive: true });
  const dir = mkdtempSync(join(parent, 'rtc-count-'));
  try {
    const log = join(dir, 'nav.log');
    const args = ['tools/nav.mjs', firmware, '--web-build', web, '--out', dir,
                  '--sim', '1', '--env', 'CCLOG=1', '--settle', '320',
                  '--idle', '180', '--clockevery', '60'];
    if (values['identity-hints']) args.push('--identity-hints', values['identity-hints']);
    const run = spawnSync('tools/cap.sh', ['-m', '8', log, '--', process.execPath, ...args],
                          { timeout: 180000 });
    if (run.error) throw run.error;
    assert.equal(run.status, 0, 'clock sampler exit status');
    const writes = Array.from({ length: 16 }, () => []);
    let samples = 0;
    for (const line of readFileSync(log, 'utf8').split('\n')) {
      const wr = line.match(/\[cclog\] WR  reg([0-9A-F]+) = ([0-9A-F]+)/);
      if (wr) writes[parseInt(wr[1], 16)].push(parseInt(wr[2], 16));
      const sample = line.match(/ ccw=\[([^\]]*)\]/);
      if (!sample) continue;
      const expected = [];
      for (const [reg, bytes] of writes.entries())
        if (bytes.length)
          expected.push(reg.toString(16) + ':' + bytes.length + '/' + bytes.at(-1).toString(16));
      assert.ok(expected.length, 'missing bus traffic');
      assert.equal(sample[1], expected.join(','), 'CCONT sample ' + samples++);
    }
    assert.equal(samples, 3);
    console.log('PASS RTC clock-history', samples, 'samples match the serial log');
  } finally {
    rmSync(dir, { recursive: true, force: true });
  }
}

function replay(name, scenario) {
  mkdirSync(parent, { recursive: true });
  const dir = mkdtempSync(join(parent, 'rtc-' + name + '-'));
  try {
    installRtcProbe(dir, web, scenario.page);
    const log = join(dir, 'nav.log');
    const args = ['tools/nav.mjs', firmware, '--web-build', dir, '--out', dir, '--sim', '1',
                  '--settle', '1120', '--per', '48', '--env', 'CCLOG=1'];
    if (scenario.delay !== undefined)
      args.push('--env', 'POWER_ON_AFTER_MS=' + scenario.delay);
    if (values['identity-hints']) args.push('--identity-hints', values['identity-hints']);
    args.push('--', ...(arm + ' ' + scenario.keys).split(' '));
    const run = spawnSync('tools/cap.sh', ['-m', '8', log, '--', process.execPath, ...args],
                          { timeout: 900000 });
    if (run.error) throw run.error;
    const output = readFileSync(log, 'utf8');
    assert.equal(run.status, 0, output.slice(-800));
    check(dir, output, name, scenario);
  } finally {
    rmSync(dir, { recursive: true, force: true });
  }
}

function nativeKeys(cancelled, replay) {
  // Same 3310 menu and 60 Hz cadence as nav. KEYSEQ holds real lines.
  const keys = arm + (cancelled ? ' ' + cancel : '') + ' pwr@155';
  const matrix = { menu: '4,3', up: '0,1', down: '1,1', c: '0,4',
                   0: '0,2', 7: '3,4', 1: '1,2', pwr: 'pwr' };
  let at = 1120 * 216667;
  return keys.split(' ').map((token, i) => {
    const [key, frames = 48] = token.split('@');
    assert.ok(matrix[key], key);
    const hold = key === 'pwr' ? frames * 216667 : 600000;
    // Exercise both runner input paths. Replaying the first menu key
    // after an automatic wake would dismiss the alarm or open a menu.
    if (replay && i === 0) {
      writeFileSync(replay, JSON.stringify([{ key, cycle: at, hold }]));
      at += frames * 216667;
      return null;
    }
    const event = matrix[key] + '@' + at + ':' + hold;
    at += frames * 216667;
    return event;
  }).filter(Boolean).join(';');
}

function native(name) {
  const gui = name === 'sdl' || name === 'key-sdl';
  const ringAfterKey = name === 'key-headless-ring' || name === 'key-sdl';
  const keyStart = name === 'key-headless' || ringAfterKey;
  const cancelled = name === 'native-cancel';
  // GUIQUITAT counts a new budget after restart. The headless limit
  // includes the instructions from both boots.
  const budget = String(gui ? 240000000 : cancelled || ringAfterKey ? 310000000 : 260000000);
  mkdirSync(parent, { recursive: true });
  const dir = mkdtempSync(join(parent, 'rtc-' + name + '-'));
  try {
    const replay = gui || keyStart ? join(dir, 'keys.json') : null;
    const env = {
      PATH: process.env.PATH, HOME: dir, TMPDIR: dir,
      SIM_OUT: join(dir, 'sim'), LCDOUT: join(dir, 'lcd.pgm'),
      GSM_LINK: '0', CCLOG: '1', KEYSEQ: nativeKeys(cancelled, replay),
    };
    if (replay) env.REPLAY = replay;
    if (keyStart) {
      // The handset resets the radio. Keep the host cell inputs for both boots.
      Object.assign(env, {
        POWER_ON_AFTER_MS: '1000', RTC_SYSTEM_TIME: '1', RTC_SYSTEM_TIME_SECONDS: '45296',
        GSM_BTS_TIME: 'fixed', GSM_BTS_CIPHER: 'A5/1', REPLAY_BTS_RAND: join(dir, 'input'),
      });
      writeFileSync(env.REPLAY_BTS_RAND, Uint8Array.from({ length: 16 }, (_, i) => i));
    }
    if (name === 'alarm-first') env.POWER_ON_AFTER_MS = '60000';
    if (name === 'c54x') {
      Object.assign(env, { DSP54_COSIM: '1', DSP54_EXEC: 'inline',
                           DSP54_RATIO_NUM: '7', DSP54_RATIO_DEN: '2',
                           DSP54_IMAGE: resolve('build/rom6_full_stitched.bin') });
    } else {
      env.HLE_COLD_BOOT = '1';
    }
    if (gui) Object.assign(env, {
      GUI: '1', GUIQUITAT: budget, GUIREALTIME: '0', GUIVSYNC: '0', GUIAUDIO: '0',
      SDL_VIDEODRIVER: 'dummy', SDL_AUDIODRIVER: 'dummy', GUI_RENDERER: 'software',
    });
    const log = join(dir, 'trace.log');
    const run = spawnSync('tools/cap.sh', ['-m', '8', log, '--',
                          gui ? values.gui : values.trace, firmware, budget],
                          { env, timeout: 360000, killSignal: 'SIGKILL' });
    if (run.error) throw run.error;
    const output = readFileSync(log, 'utf8');
    assert.equal(run.status, 0, output.slice(-800));
    const presses = Array.from(output.matchAll(/\[keyseq\] PRESS (\S+)/g), m => m[1]);
    const menus = output.match(/^REPLAY: key DOWN menu /gm) || [];
    assert.equal(menus.length, replay ? 1 : 0, 'menu replayed after restart');
    assert.equal(presses.length + menus.length, cancelled ? 30 : 20);
    assert.equal(presses.at(-1), 'PWR');
    assert.equal(presses.filter(k => k === 'PWR').length, 1);
    assert.ok(output.includes('WR  reg0B = 01') && output.includes('WR  reg0C = 07'));
    const wake = output.split('RTC_WAKE: ');
    assert.equal(wake.length, cancelled || keyStart ? 1 : 2);
    assert.ok(wake[0].lastIndexOf('[keyseq] RELEASE') > wake[0].lastIndexOf('PRESS PWR'));
    if (name === 'alarm-first')
      assert.match(output, /POWER_REPLAY: delay_ms=60000 before=25247 after=25260 source=RTC/);
    if (keyStart) {
      const [before, boot, extra] = output.split('POWER_REPLAY: ');
      assert.ok(before.includes('PRESS PWR'));
      assert.ok(boot, 'scheduled start missing');
      assert.equal(extra, undefined, 'scheduled twice');
      const clock = boot.match(/^delay_ms=1000 before=(\d+) after=(\d+) source=PWR/);
      assert.ok(clock, boot.slice(0, 190));
      // The seed ends in 56s. Loading 07:00 preserves that phase, four
      // seconds behind the minute boundary used by the unseeded replay.
      assert.deepEqual(clock.slice(1), ['25243', '25244'], '07:00:43 to 07:00:44');
      for (const phase of [before, boot])
        assert.equal(phase.split('[gsm-cipher] A5/1 registration enabled').length, 2);
      assert.match(boot, /WR  reg07 = 00/);
      assert.ok(!boot.includes('[keyseq]'));
      if (gui) {
        assert.ok(before.includes('=== stopped: POWER-OFF'));
        assert.ok(boot.includes('=== GUI: warm reboot (PWR / R)'));
        assert.ok(boot.includes('=== stopped: GUIQUITAT reached'));
      } else {
        assert.ok(boot.includes('=== stopped: budget reached'));
      }
      const acks = Array.from(boot.matchAll(/ACK reg0E &= ~A0 .*?mono=(\d+)/g), m => Number(m[1]));
      assert.equal(acks.length, ringAfterKey ? 1 : 0, 'alarm and minute acknowledged together');
      if (ringAfterKey) {
        // 07:00:44 at restart has a fractional part. The minute carry
        // falls 15 to 16 seconds later. Allow the following IRQ dispatch.
        assert.ok(acks[0] > 15 * 13_000_000 && acks[0] < 17 * 13_000_000,
                  'alarm acknowledgement cycle ' + acks[0]);
      }
      const screen = softkey(env.LCDOUT);
      assert.equal(screen, ringAfterKey ? 'Snooze' : 'Menu');
      console.log('PASS RTC', name, 'one second on battery', clock[1], clock[2], screen, ...acks);
      return;
    }
    if (cancelled) {
      assert.ok(output.includes('=== stopped: POWER-OFF'));
      assert.ok(!output.includes('ACK reg0E &= ~A0'));
    } else {
      assert.ok(wake[1].startsWith('seconds=25260 int=0xB0 power-key=0'));
      assert.ok(!wake[1].includes('[keyseq]') && !wake[1].includes('KEYRELEASE:'));
      assert.equal(wake[1].split('ACK reg0E &= ~A0').length, 2);
      assert.equal(softkey(env.LCDOUT), 'Snooze');
      if (gui) {
        assert.ok(wake[0].includes('=== stopped: POWER-OFF'));
        assert.ok(wake[0].includes('=== GUI: warm reboot (RTC)'));
        assert.ok(wake[1].includes('=== stopped: GUIQUITAT reached'));
      } else {
        assert.ok(wake[1].includes('=== stopped: budget reached'));
        assert.ok(wake[1].includes('steps=' + budget + ' '));
        const cycles = Number(wake[1].match(/^  cycles=(\d+)/m)?.[1]);
        // Count both boots but exclude the roughly 13 seconds parked on battery.
        assert.ok(cycles > 700000000 && cycles < 820000000, 'active cycles ' + cycles);
      }
    }
    console.log('PASS RTC', name, cancelled ? 'stayed off' : '07:01 key-free wake and Snooze');
  } finally {
    rmSync(dir, { recursive: true, force: true });
  }
}

const nativeCases = ['headless', 'sdl', 'native-cancel', 'c54x',
                     'key-headless', 'key-headless-ring', 'key-sdl', 'alarm-first'];
if (nativeCases.includes(values.case)) {
  native(values.case);
} else {
  if (values.case === 'all' || values.case === 'clock-history') clockHistory();
  else assert.ok(Object.hasOwn(cases, values.case), 'unknown alarm case');
  for (const [name, scenario] of Object.entries(cases))
    if (values.case === 'all' || values.case === name) replay(name, scenario);
}
