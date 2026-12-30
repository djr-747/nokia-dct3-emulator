// 3310 NHM-5 v5.79, inline and parallel C54x. Run from the checkout under safe_run.sh
// after building trace, gui and web-cosim. DIFFTRACE folds the pre-step PC,
// r0-r15 and CPSR on every instruction. SDL can quit at a later host poll.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { existsSync, mkdirSync, mkdtempSync, readFileSync, rmSync } from 'node:fs';
import { createRequire } from 'node:module';
import { join, resolve } from 'node:path';
import { parseArgs } from 'node:util';
import { readIdentityHints } from '../tools/nav_eeprom.mjs';

const { values: paths } = parseArgs({ options: {
  trace: { type: 'string', default: 'build/dct3_boot_trace' },
  gui: { type: 'string', default: 'build/dct3_boot_trace_gui' },
  web: { type: 'string', default: 'web/cosim' },
  firmware: { type: 'string', default: 'firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls' },
  'identity-hints': { type: 'string' },
  'reset-probe': { type: 'boolean', default: false },
} });
const until = 12_000_000;
const every = 10_000;
const checkpoints = until / every + 1;
const steps = until + 1; // Include the checkpoint before instruction 12,000,001.
const page = 'firmware/bootrom/bootrom.bin';
const boot = existsSync(page) ? readFileSync(page) : null;
const image = readFileSync(paths.firmware);
const hints = paths['identity-hints'] ? readIdentityHints(paths['identity-hints']) : {};
const root = process.cwd();

function recorder(label) {
  const rows = [];
  function record(line) {
    if (!line.startsWith('DIFFTRACE chk ')) return;
    if (rows.length === checkpoints && label === 'SDL') return;
    assert.ok(rows.length < checkpoints, label + ' exceeded its step budget');
    const match = /^DIFFTRACE chk step=(\d+) hash=([0-9a-f]{16}) pc=([0-9a-f]{8})$/.exec(line);
    assert.ok(match, label + ' malformed checkpoint');
    assert.equal(Number(match[1]), rows.length * every, label + ' checkpoint cadence');
    rows.push(line);
  }
  function finish(reference) {
    assert.equal(rows.length, checkpoints, label + ' incomplete trace');
    if (reference) {
      for (const [i, row] of rows.entries())
        assert.equal(row, reference[i], label + ' diverged by step ' + i * every);
    }
    return rows;
  }
  return { record, finish };
}

function nativeOutput(tmp, gui, label, probes, limit = steps) {
  const dir = join(tmp, label);
  mkdirSync(dir);
  const env = {
    PATH: process.env.PATH, HOME: dir, TMPDIR: dir, GSM_LINK: '0',
    SIM_OUT: join(dir, 'sim'), LCDOUT: join(dir, 'lcd.pgm'),
    DSP54_COSIM: '1', DSP54_EXEC: 'inline',
    ...probes,
  };
  if (gui) Object.assign(env, {
    GUI: '1', GUIQUITAT: String(limit), GUIREALTIME: '0', GUIVSYNC: '0', GUIAUDIO: '0',
    SDL_VIDEODRIVER: 'dummy', SDL_AUDIODRIVER: 'dummy', GUI_RENDERER: 'software',
  });
  const run = spawnSync(gui ? paths.gui : paths.trace, [paths.firmware, String(limit)], {
    env, encoding: 'utf8', timeout: 120_000, maxBuffer: 4 * 1024 * 1024,
  });
  if (run.error) throw run.error;
  const output = run.stdout + '\n' + run.stderr;
  assert.equal(run.status, 0, label + ' failed\n' + output.slice(-800));
  assert.match(output, gui ? /=== stopped: GUIQUITAT reached ===/ : /=== stopped: budget reached ===/);
  return output;
}

// DIFFTRACE disables wait batching. With only timed snapshots, SDL
// can batch between samples. The first long wait on this firmware
// occurs after 13 million instructions, beyond the DIFFTRACE run.
// Use an odd stride and check the sample at the very first step.
function nativeSnapshots(tmp, gui, threaded = false) {
  const label = (gui ? 'SDL' : 'headless') + (threaded ? ' parallel' : '') + ' snapshots';
  const stride = 1_000_003;
  const samples = 20;
  const output = nativeOutput(tmp, gui, label, {
    SNAPTRACE_EVERY: String(stride), SNAPTRACE_FROM: '0',
    ...(threaded && {
      DSP54_EXEC: 'threaded', DSP54_THREAD_SCHED: 'parallel', DSP54_THREAD_WINDOW: '64',
    }),
  }, (samples - 1) * stride + 1);
  const rows = output.split('\n').filter(line => line.startsWith('[snaptrace] '));
  assert.equal(rows.length, samples, label + ' sample count');
  rows.forEach((line, i) => {
    const step = Number(/^\[snaptrace\] completed=(\d+) /.exec(line)?.[1]);
    assert.equal(step, 1 + i * stride, label + ' sample step');
  });
  return rows;
}

function native(tmp, gui, reference) {
  const label = gui ? 'SDL' : 'headless';
  const output = nativeOutput(tmp, gui, label, {
    DIFFTRACE: '1', DIFFTRACE_EVERY: String(every),
  });
  const trace = recorder(label);
  for (const line of output.split('\n')) trace.record(line);
  const rows = trace.finish(reference);
  if (gui) return; // GUIQUITAT is handled on a host poll after the target.
  const cycles = /^  cycles=(\d+) /m.exec(output);
  const counts = /^  IRQs raised: (\d+)  FIQs raised: (\d+) /m.exec(output);
  assert.ok(cycles && counts, 'missing native clock or interrupt totals');
  return { rows, cycles: Number(cycles[1]), irqs: Number(counts[1]), fiqs: Number(counts[2]) };
}

// The optional test module wraps the real device tick to latch a request
// mid-batch. A manual reset alone cannot exercise an old batch deadline.
function checkBatchReset(m, cyclePaced, label) {
  m._dct3_web_difftrace(0, 0, 0, 0);
  assert.equal(m._test_web_wild_pc_after(), 16, label + ' manual reset grace');
  m._dct3_web_run(100000);
  m._test_web_reset_after(37);
  if (cyclePaced) m._dct3_web_run_cycles(1000);
  else m._dct3_web_run(1000);
  assert.equal(m._dct3_web_step(), 0, label + ' reset ended batch');
  assert.equal(m._dct3_web_cycles(), 0, label + ' new clock');
  assert.equal(m._dct3_web_trace_count(), 0, label + ' new trace');
  assert.equal(m._test_web_wild_pc_after(), 16, label + ' reset grace');
  m._dct3_web_run_cycles(0);
  m._dct3_web_run(0);
  assert.equal(m._dct3_web_step(), 0, label + ' empty batch');
  m._dct3_web_run(1);
  assert.equal(m._dct3_web_step(), 1, label + ' resume');
  assert.ok(m._dct3_web_cycles() > 0, label + ' clock resumed');
  console.log('PASS ' + label + ' reset during batch and fault grace');
}

async function web(cyclePaced, reference) {
  const label = cyclePaced ? 'WASM cycles' : 'WASM steps';
  const trace = recorder(label);
  const factory = createRequire(import.meta.url)(resolve('dct3.js'));
  const m = await factory({ printErr: trace.record, rom6IdentityHints: hints });
  m.FS.writeFile('/fw.fls', image);
  // An external firmware image may have been built without a reset page.
  // Mirror the native selection in both directions, including the fallback.
  const dest = '/' + page;
  if (boot) {
    m.FS.mkdirTree('/firmware/bootrom');
    m.FS.writeFile(dest, boot);
  } else if (m.FS.analyzePath(dest).exists) {
    m.FS.unlink(dest);
  }
  const setenv = m.cwrap('dct3_web_setenv', null, ['string', 'string']);
  setenv('GSM_LINK', '0');
  setenv('DSP54_EXEC', 'inline');
  m._dct3_web_difftrace(1, every, 0, 0);
  assert.equal(m._dct3_web_boot(), 0, label + ' boot');
  assert.equal(m._dct3_web_cycles(), 0, label + ' cold boot clock');
  assert.equal(typeof m._test_web_reset_after === 'function', paths['reset-probe'],
               label + ' reset probe build');
  if (paths['reset-probe'])
    assert.equal(m._test_web_wild_pc_after(), 16, label + ' cold boot grace');
  m._dct3_web_trace_on(1);
  if (cyclePaced) {
    const batch = 216667;
    while (steps - m._dct3_web_step() > batch) {
      const start = m._dct3_web_cycles();
      m._dct3_web_run_cycles(batch);
      assert.ok(m._dct3_web_cycles() >= start + batch, label + ' stalled or reset');
    }
  }
  const left = steps - m._dct3_web_step();
  assert.ok(left >= 0, label + ' overshot the instruction target');
  m._dct3_web_run(left);
  assert.equal(m._dct3_web_step(), steps);
  trace.finish(reference);
  const state = {
    cycles: m._dct3_web_cycles(), fiqs: m._dct3_web_fiqs(), irqs: m._dct3_web_irqs(),
    writes: m._dct3_web_lcd_writes(),
    regs: Array.from({ length: 17 }, (_, i) => m._dct3_web_reg(i)),
    trace: Array.from({ length: m._dct3_web_trace_count() }, (_, i) => [
      m._dct3_web_trace_step(i), m._dct3_web_trace_cyc(i), m._dct3_web_trace_pc(i),
    ]),
    lcd: m.HEAPU8.slice(m._dct3_web_fb(), m._dct3_web_fb() + 504),
  };
  assert.ok(state.trace.length > 1 && state.trace.at(-1)[1] <= state.cycles);
  assert.equal(m._dct3_web_warm_reset(), 0, label + ' warm reset');
  assert.equal(m._dct3_web_step(), 0, label + ' warm reset step');
  assert.equal(m._dct3_web_cycles(), 0, label + ' warm reset clock');
  assert.equal(m._dct3_web_trace_count(), 0, label + ' warm reset trace');
  if (paths['reset-probe']) checkBatchReset(m, cyclePaced, label);
  return state;
}

const base = resolve(process.env.TMPDIR || 'tmp');
mkdirSync(base, { recursive: true });
const tmp = mkdtempSync(join(base, 'runner-parity-'));
try {
  const { rows: reference, cycles, irqs, fiqs } = native(tmp, false);
  native(tmp, true, reference);
  const snapshots = nativeSnapshots(tmp, false);
  assert.deepEqual(nativeSnapshots(tmp, true), snapshots, 'SDL and headless snapshots');
  assert.deepEqual(nativeSnapshots(tmp, false, true), snapshots, 'parallel headless snapshots');
  assert.deepEqual(nativeSnapshots(tmp, true, true), snapshots, 'parallel SDL snapshots');
  process.chdir(paths.web);
  const oneBatch = await web(false, reference);
  const paced = await web(true, reference);
  assert.deepEqual(paced, oneBatch, 'browser step and cycle budgets');
  assert.equal(paced.irqs, irqs, 'headless vs browser IRQ');
  assert.equal(paced.fiqs, fiqs, 'headless vs browser FIQ');
  assert.equal(paced.cycles, cycles, 'headless vs browser machine cycles');
  assert.ok(paced.fiqs > 0 && paced.irqs > 0 && paced.writes > 0, 'interrupt and LCD coverage');
  console.log('PASS headless, SDL and both WASM budgets, ' + checkpoints + ' checkpoints, ' +
              snapshots.length + ' native snapshots, ' + paced.cycles + ' cycles, ' + paced.fiqs + ' FIQ, ' + paced.irqs + ' IRQ, ' +
              paced.writes + ' LCD writes');
} finally {
  process.chdir(root);
  rmSync(tmp, { recursive: true, force: true });
}
