// Run under tools/safe_run.sh with an SSD-backed TMPDIR after building
// the headless and GUI runners. Uses a generated guest and SDL dummy I/O.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { softwareRestartProgram } from './nhm5_program.mjs';

const parent = resolve(process.env.TMPDIR || 'tmp');
mkdirSync(parent, { recursive: true });

function check(dir, mode, gui) {
  const flash = join(dir, 'reset.fls');
  writeFileSync(flash, softwareRestartProgram({ waitForFrame: true }));
  const log = join(dir, 'trace.log');
  const exe = 'build/dct3_boot_trace' + (gui ? '_gui' : '');
  const hle = mode === 'hle';
  const env = {
    PATH: process.env.PATH, HOME: dir, TMPDIR: dir, MODEL: '3310',
    SIM_OUT: join(dir, 'sim'), LCDOUT: join(dir, 'lcd.pgm'), GSM_LINK: '0', CCLOG: '1',
  };
  // The first boot lasts long enough to finish this tap. Nothing
  // from the old input queue should be sent again after either reset.
  env.REPLAY = join(dir, 'keys.json');
  writeFileSync(env.REPLAY, JSON.stringify([{ key: '1', cycle: 40000, hold: 20000 }]));
  if (hle) env.HLE_COLD_BOOT = '1';
  else Object.assign(env, { DSP54_COSIM: '1', DSP54_EXEC: mode });
  if (gui) Object.assign(env, {
    GUI: '1', GUICOSIM: hle ? '0' : '1', GUIQUITAT: '280000', GUIREALTIME: '0', GUIVSYNC: '0',
    GUI_RENDERER: 'software', SDL_VIDEODRIVER: 'dummy', SDL_AUDIODRIVER: 'dummy',
    GUIAUDIO: mode === 'threaded' ? '1' : '0', GUI_AUDIO_TIMELINE: '1',
  });
  const result = spawnSync('tools/cap.sh', ['-m', '2', log, '--', exe, flash, '560000'],
                           { env, timeout: 20000, killSignal: 'SIGKILL' });
  if (result.error) throw result.error;
  const output = readFileSync(log, 'utf8');
  assert.equal(result.status, 0, output.slice(-600));
  assert.match(output, hle ? /DSP backend = event-driven cold loader/ : /DSP backend = C54x/);
  assert.doesNotMatch(output, /=== GUI: warm reboot|watchdog expired|RTC_WAKE:|WR  reg05 = 00/);
  assert.equal(output.match(/\[reset\] CATCH/g)?.length, 2);
  assert.equal(output.match(/^REPLAY: key DOWN 1 /gm)?.length, 1);
  assert.equal(output.match(/^REPLAY: key UP /gm)?.length, 1);
  assert.equal(output.match(/WR  reg05 = 01/g)?.length, 1);
  assert.match(output, /REG-RESULT final .*reset_count=2\b/);
  if (gui) {
    const quit = output.match(/GUIQUITAT reached @step (\d+) rtc_mono_cycles=(\d+)/);
    assert.ok(quit, 'no frame after the last reset');
    assert.ok(+quit[1] >= 280000 && +quit[1] < 560000, 'cumulative instruction count');
    assert.ok(+quit[2] >= 216667 && +quit[2] < 216700, 'first frame of the new clock');
  } else {
    assert.match(output, /=== stopped: budget reached/);
  }
  console.log('PASS', gui ? 'SDL' : 'headless', mode, 'two software restarts');
}

for (const gui of [false, true]) {
  for (const mode of ['hle', 'inline', 'threaded']) {
    const dir = mkdtempSync(join(parent, 'software-reset-'));
    try {
      check(dir, mode, gui);
    } finally {
      rmSync(dir, { recursive: true, force: true });
    }
  }
}
