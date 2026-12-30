// Replay the web menu sequence over a real PTY. Run via tools/safe_run.sh.
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { existsSync, readFileSync, writeFileSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { setTimeout as delay } from 'node:timers/promises';
import { checkTransfer } from './irda_handsets.mjs';

function phoneKeys(dir, phone) {
  // REPLAY resolves soft keys and digits against the active board.
  const timeline = [];
  let frame = phone.settle;
  for (const token of phone.keys.split(' ')) {
    const [key, frames = '55'] = token.split('@');
    if (key !== 'wait') timeline.push({ key, cycle: frame * 216667, hold: 600000 });
    frame += Number(frames);
  }
  const path = join(dir, 'keys.json');
  writeFileSync(path, JSON.stringify(timeline));
  return { path, end: frame * 216667 };
}

function launch(log, env, ...args) {
  const child = spawn('tools/cap.sh', ['-m', '8', log, '--', ...args],
    { env, stdio: 'ignore', timeout: 300000 });
  const done = new Promise(resolve => {
    child.once('close', resolve);
    child.once('error', resolve);
  });
  return { done, child, log: () => existsSync(log) ? readFileSync(log, 'utf8') : '' };
}

async function waitForPort(phone) {
  const until = performance.now() + 140000;
  while (performance.now() < until && phone.child.exitCode === null && !phone.child.signalCode) {
    const log = phone.log();
    const path = /\[irda\] peer=(\/dev\/pts\/\d+) SIR/.exec(log);
    if (path && log.includes('[irda] baud=9600')) return path[1];
    await delay(30);
  }
  throw Error('No listening infrared port\n' + phone.log().slice(-900));
}

export async function nativeRoundtrip(values, dir, profile, input, result) {
  const { model, rom5 } = values;
  const gui = values.case === 'sdl', cosim = values.cosim || rom5;
  const keys = phoneKeys(dir, profile);
  const budget = String(gui ? keys.end : Math.ceil(keys.end / 2) + 50000000);
  const env = { PATH: process.env.PATH, HOME: dir, TMPDIR: dir, MODEL: model,
    SIM_OUT: join(dir, 'sim'), LCDOUT: join(dir, 'lcd.pgm'), EE5110SAVE: join(dir, 'external.bin'),
    GSM_LINK: '0', REPLAY: keys.path, IRDAPTY: '1' };
  // KEYSEQ owns the electrical power key. SDL remains open after shutdown.
  if (!gui) env.KEYSEQ = 'pwr@' + keys.end + ':39000000';
  if (values.eeprom) env.EEPROM = values.eeprom;
  if (values.cell) {
    env.BTS_ARFCN = values.cell.split(':')[0];
    env.DSP54_RF_CELLS = values.cell;
  }
  if (cosim) {
    env.DSP54_COSIM = '1';
    env.DSP54_EXEC = 'inline';
    if (rom5) {
      assert.ok(!values.rom6, 'Select one DSP image');
      env.BOARD = model === '8210' ? '8210-r5-sharp' : model + '-r5';
    } else if (values.rom6) env.DSP54_IMAGE = resolve(values.rom6);
  } else env.HLE_COLD_BOOT = '1';
  // The PTY peer runs on the host clock. Match the normal GUI pace even
  // on the dummy driver so Options cannot overtake the incoming card.
  // Stop on the key timeline. A phone waiting for a new channel scan
  // can spend many guest seconds asleep with very few ARM instructions.
  if (gui) Object.assign(env, { GUI: '1', DSP54_BENCH_MCU_CYCLES: budget,
    GUIQUITAT: budget, GUIREALTIME: '1', GUIVSYNC: '0',
    GUIAUDIO: '0', SDL_VIDEODRIVER: 'dummy', SDL_AUDIODRIVER: 'dummy', GUI_RENDERER: 'software' });
  const phone = launch(join(dir, 'phone.log'), env, gui ? values.gui : values.trace,
    values.firmware, budget);
  let peer;
  try {
    const port = await waitForPort(phone);
    peer = launch(join(dir, 'peer.log'), env, process.execPath, 'tools/irda.mjs',
      port, '--send', input, '--receive', result, '--timeout', '200');
    const status = await Promise.race([peer.done, phone.done.then(async () => {
      // A stopped phone can leave the peer waiting for its own timeout.
      if (peer.child.exitCode === null) await delay(300);
      if (peer.child.exitCode === null) peer.child.kill();
      return peer.done;
    })]);
    const log = peer.log();
    if (status !== 0) {
      const events = phone.log().split('\n').filter(line =>
        /\[irda\]|GUIQUITAT reached|CATCH reason=|=== stopped:/.test(line));
      assert.fail(log.slice(-900) + '\n' + events.slice(-12).join('\n'));
    }
    assert.equal(await phone.done, 0, phone.log().slice(-500));
    const trace = phone.log();
    function check(pattern) {
      assert.ok(pattern.test(trace), 'Expected ' + pattern + '\n' + trace.slice(-650));
    }
    check(/\[irda\] baud=115200/);
    check(cosim ? /DSP backend = C54x/ : /DSP backend = event-driven cold loader/);
    if (rom5) check(/\[board\] .* mask=rom5 /);
    const fault = /^.*(?:unmodeled|WARN unknown key|SIR I\/O failure|execution stopped|CATCH reason=).*$/m.exec(trace);
    assert.equal(fault?.[0], undefined);
    if (gui) {
      check(/=== stopped: (?:budget reached|GUIQUITAT reached)/);
      const cycles = /^  cycles=(\d+)/m.exec(trace);
      assert.ok(cycles && Number(cycles[1]) >= keys.end, 'GUI stopped during replay');
    } else {
      check(/PRESS PWR/);
      check(/=== stopped: POWER-OFF/);
    }
    checkTransfer(log, model, profile, 115200, readFileSync(input).length);
    assert.ok(log.includes('[irda] received ' + profile.returned.length + ' bytes'));
    assert.equal(readFileSync(result, 'utf8'), profile.returned);
    console.log('PASS', model, values.case, rom5 ? 'C54x ROM5' : cosim ? 'C54x' : 'HLE v2',
      'PTY contact round trip', profile.returned.length, 'bytes');
  } finally {
    for (const process of [peer, phone]) {
      if (!process) continue;
      if (process.child.exitCode === null) process.child.kill();
      await process.done;
    }
  }
}
