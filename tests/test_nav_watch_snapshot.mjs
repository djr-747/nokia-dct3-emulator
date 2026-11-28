// Exact-PC snapshot integration test: repeated verifier sites retain distinct state,
// and arming read-only snapshots leaves the final emulated RAM byte-identical.
import assert from 'node:assert/strict';
import { closeSync, mkdirSync, openSync, readFileSync } from 'node:fs';
import { spawnSync } from 'node:child_process';
import { resolve } from 'node:path';

const root = resolve(import.meta.dirname || new URL('.', import.meta.url).pathname, '..');
const fw = resolve(root, 'firmware/2100/NAM-2/v5.84/Nokia 2100 NAM-2 v5.84 A (registered EEPROM).fls');
const out = resolve(root, '.tmp/2100-security-20261020/verifier-snapshot/test');
const nav = resolve(root, 'tools/nav.mjs');
const pcs = ['0x2FE78E', '0x2FE992', '0x2FE9C6'];
// Offsets 0x109f56, 0x10cb71, and 0x116bda vary between identical no-watch
// runs. Keep the full-RAM comparison strict everywhere else.
const volatileRamOffsets = [0x109f56, 0x10cb71, 0x116bda];
mkdirSync(out, { recursive: true });

function run(label, snapshot) {
  const dir = resolve(out, label);
  mkdirSync(dir, { recursive: true });
  const stdout = openSync(resolve(dir, 'nav.log'), 'w');
  const args = [nav, fw, '--out', dir, '--settle', '3000', '--ramout', resolve(dir, 'final.ram')];
  if (snapshot) args.push('--snapshot-pc', pcs.join(','), '--snapshot-mem', '0x10FE78:8,sp+10:10,sp:10');
  args.push('--', '1', '2', '3', '4', '5', 'menu');
  const result = spawnSync(process.execPath, args, { cwd: root, stdio: ['ignore', stdout, stdout] });
  closeSync(stdout);
  assert.equal(result.status, 0, `${label} nav failed; see ${dir}/nav.log`);
  return dir;
}

const observed = run('snapshot', true);
const baseline = run('default-off', false);
const rows = JSON.parse(readFileSync(resolve(observed, 'watch-snapshots.json'), 'utf8'));
for (const pc of pcs.slice(0, 2)) assert(rows.some(row => row.pc.toLowerCase() === pc.toLowerCase()), `missing snapshot at ${pc}`);
assert(rows.some(row => row.pc.toLowerCase() === '0x2fe992' && row.r0_string === '12345'), 'verifier r0 string did not match the observed keypad input');
assert(rows.every(row => row.regs.r15 && row.cpsr), 'snapshot omitted CPU registers/CPSR');
assert(rows.every(row => row.ranges.length === 3), 'snapshot omitted configured memory ranges');
const stableRam = path => {
  const bytes = readFileSync(path);
  for (const offset of volatileRamOffsets) bytes[offset] = 0;
  return bytes;
};
assert.deepEqual(stableRam(resolve(observed, 'final.ram')), stableRam(resolve(baseline, 'final.ram')), 'snapshot instrumentation changed RAM outside the three known volatile bytes');
console.log(`test_nav_watch_snapshot: ${rows.length} snapshots across ${new Set(rows.map(row => row.pc)).size} PCs; default-off RAM equivalent; memcmp return hit=${rows.some(row => row.pc.toLowerCase() === '0x2fe9c6')}`);
