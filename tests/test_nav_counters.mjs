// Run with an HLE v2 web build and the stock 3310 NHM-5 v5.79 image.
// Shift only the two diagnostic getters. Key dispatch, timing and the LCD
// still come from the real guest, without a multi-billion-instruction wait.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { parseArgs } from 'node:util';

const { values } = parseArgs({ options: {
  'web-build': { type: 'string', default: 'web' },
  'identity-hints': { type: 'string' },
} });
const web = resolve(values['web-build']);
const parent = resolve(process.env.TMPDIR || 'tmp');
mkdirSync(parent, { recursive: true });
const dir = mkdtempSync(join(parent, 'nav-counters-'));
const firmware = 'firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls';
try {
  writeFileSync(join(dir, 'dct3.js'), `
const base = ${JSON.stringify(web)};
module.exports = async opts => {
  const m = await require(base + '/dct3.js')({ ...opts, locateFile: n => base + '/' + n });
  const wrap = m.cwrap;
  m.cwrap = (name, ...args) => {
    const f = wrap(name, ...args);
    if (name === 'dct3_web_step') return () => 5600000000 + f();
    if (name === 'dct3_web_cycles') return () => 2 ** 33 + f();
    if (name === 'dct3_web_run_cycles') return n => {
      if (n === 4000000 && m._dct3_web_step() >= 200000000)
        throw Error('sweep continued past 5.8 billion steps');
      f(n);
    };
    return f;
  };
  return m;
};
`);
  const log = join(dir, 'nav.log');
  const args = ['tools/nav.mjs', firmware, '--web-build', dir, '--out', dir, '--sim', '1',
                '--settle', '1200', '--arm', 'b', '--press-every', '100000000',
                '--press-from', '5770000000', '--end-probe-at', '5800000000'];
  if (values['identity-hints']) args.push('--identity-hints', values['identity-hints']);
  const run = spawnSync('tools/cap.sh', ['-m', '5', log, '--', process.execPath, ...args],
                        { timeout: 180000 });
  if (run.error) throw run.error;
  assert.equal(run.status, 0, readFileSync(log, 'utf8').slice(-800));
  const summary = readFileSync(join(dir, 'summary.txt'), 'utf8');
  assert.match(summary, /press\[c\] @step=5\.\d+B .* DISPATCHED/);
  const end = /END-PROBE @step=([\d.]+)B cyc=([\d.]+)B/.exec(summary);
  assert.ok(end && +end[1] >= 5.8 && +end[2] > 8.58, summary);
  console.log('PASS full-width navigation step and cycle coordinates');
} finally {
  rmSync(dir, { recursive: true, force: true });
}
