// Bounded per-store watch is default-off and observational: its run must end with
// byte-identical RAM to the same key sequence without the watch enabled.
import assert from 'node:assert/strict';
import { closeSync, mkdirSync, openSync, readFileSync } from 'node:fs';
import { spawnSync } from 'node:child_process';
import { resolve } from 'node:path';

const root = resolve(import.meta.dirname || new URL('.', import.meta.url).pathname, '..');
const fw = resolve(root, 'firmware/2100/NAM-2/v5.84/Nokia 2100 NAM-2 v5.84 A (registered EEPROM).fls');
const out = resolve(root, '.tmp/2100-security-20261020/heap-context-provenance/write-watch-test');
const nav = resolve(root, 'tools/nav.mjs');
// Identical no-watch runs vary at offsets 0x109f56, 0x10cb71, and 0x116bda;
// compare every other RAM byte exactly.
const volatileRamOffsets = [0x109f56, 0x10cb71, 0x116bda];
mkdirSync(out, { recursive: true });

function run(label, watch) {
  const dir = resolve(out, label);
  mkdirSync(dir, { recursive: true });
  const stdout = openSync(resolve(dir, 'nav.log'), 'w');
  const args = [nav, fw, '--out', dir, '--ramout', resolve(dir, 'final.ram')];
  if (watch) args.push('--wrwatch-range', '0x115d84:8');
  args.push('--', '1', '2', '3', '4', '5', 'menu');
  const result = spawnSync(process.execPath, args, { cwd: root, stdio: ['ignore', stdout, stdout] });
  closeSync(stdout);
  assert.equal(result.status, 0, `${label} nav failed; see ${dir}/nav.log`);
  return dir;
}

const observed = run('observed', true);
const baseline = run('default-off', false);
const log = JSON.parse(readFileSync(resolve(observed, 'write-watch.json'), 'utf8'));
assert.deepEqual(log.range, { addr: '0x115d84', len: 8 });
assert(log.events.length > 0, 'range watch captured no stores');
assert.equal(log.dropped, 0, 'write-event ring overflowed');
assert(log.events.some(e => e.pc === '0x3078a6' && e.size === 4), 'range watch missed the STM store');
for (const e of log.events) {
  const addr = Number.parseInt(e.addr, 16), size = e.size;
  assert(Number.isInteger(e.step) && e.step > 0, 'event omitted exact step');
  assert(/^0x[0-9a-f]+$/i.test(e.pc), 'event omitted PC');
  assert([1, 2, 4].includes(size), `unexpected store width ${size}`);
  assert(addr < 0x115d8c && addr + size > 0x115d84, 'event did not intersect watched range');
  assert(/^0x[0-9a-f]+$/i.test(e.old) && /^0x[0-9a-f]+$/i.test(e.new), 'event omitted old/new values');
}
const stableRam = path => {
  const bytes = readFileSync(path);
  for (const offset of volatileRamOffsets) bytes[offset] = 0;
  return bytes;
};
assert.deepEqual(stableRam(resolve(observed, 'final.ram')), stableRam(resolve(baseline, 'final.ram')), 'range watch changed RAM outside the three known volatile bytes');
console.log(`test_nav_write_watch_range: ${log.events.length} exact stores; no ring overflow; watched/default-off RAM identical`);
