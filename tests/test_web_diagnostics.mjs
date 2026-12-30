// NHM-5 v5.79. Check write observers against the browser's actual data
// handlers and LCD output. Run under safe_run with the local web build.
import assert from 'node:assert/strict';
import { existsSync, readFileSync } from 'node:fs';
import { createRequire } from 'node:module';
import { resolve } from 'node:path';
import { parseArgs } from 'node:util';
import { readIdentityHints } from '../tools/nav_eeprom.mjs';

const { values: opts } = parseArgs({ options: {
  web: { type: 'string', default: 'web/cosim' },
  firmware: { type: 'string', default: 'firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls' },
  'identity-hints': { type: 'string' },
} });
const firmware = readFileSync(opts.firmware);
const hints = opts['identity-hints'] ? readIdentityHints(opts['identity-hints']) : {};
const page = 'firmware/bootrom/bootrom.bin';
const boot = existsSync(page) ? readFileSync(page) : null;
process.chdir(opts.web);
const create = createRequire(import.meta.url)(resolve('dct3.js'));

async function start() {
  const m = await create({ rom6IdentityHints: hints });
  m.FS.writeFile('/fw.fls', firmware);
  if (boot) {
    m.FS.mkdirTree('/firmware/bootrom');
    m.FS.writeFile('/' + page, boot);
  }
  const setenv = m.cwrap('dct3_web_setenv', null, ['string', 'string']);
  setenv('GSM_LINK', '0');
  setenv('DSP54_EXEC', 'inline');
  assert.equal(m._dct3_web_boot(), 0);
  return m;
}

function state(m) {
  return {
    step: m._dct3_web_step(), cycles: m._dct3_web_cycles(),
    writes: m._dct3_web_lcd_writes(),
    regs: Array.from({ length: 17 }, (_, i) => m._dct3_web_reg(i)),
    lcd: m.HEAPU8.slice(m._dct3_web_fb(), m._dct3_web_fb() + 504),
  };
}

const plain = await start();
const m = await start();
const steps = 4_800_000;
// The range watch sees the data port only. LCD capture also sees commands.
const data = 0x2002e;
m._dct3_web_wrrange_on(data, 1);
m._dct3_web_lcdlog_on(1);
plain._dct3_web_run(steps);
m._dct3_web_run(steps);
assert.deepEqual(state(m), state(plain));
assert.equal(plain._dct3_web_lcdlog_w(), 0);
assert.equal(plain._dct3_web_wrrange_count(), 0);
const writes = m._dct3_web_lcdlog_w();
assert(writes > 0 && writes < 4096);
assert.equal(m._dct3_web_wrrange_dropped(), 0);
function dataWords() {
  return Array.from({ length: m._dct3_web_lcdlog_w() },
    (_, i) => m._dct3_web_lcdlog_at(i)).filter(w => w & 0x100);
}
const words = dataWords();
assert(words.length > 0 && words.length < writes);
assert.equal(m._dct3_web_wrrange_count(), words.length);
let last = 0;
for (let i = 0; i < words.length; ++i) {
  const addr = m._dct3_web_wrrange_addr(i);
  const step = m._dct3_web_wrrange_step(i);
  const width = m._dct3_web_wrrange_size(i);
  assert.equal(addr, data);
  assert(step > last && step < steps);
  last = step;
  const word = (m._dct3_web_wrrange_new(i) & 255) |
    0x100 | ((width === 4 ? 2 : width === 2 ? 1 : 0) << 9);
  assert.equal(words[i], word);
}
assert.equal(m._dct3_web_lcdlog_at(writes), 0);
m._dct3_web_wrrange_on(0, 0);
m._dct3_web_lcdlog_on(0);
m._dct3_web_run(steps);
plain._dct3_web_run(steps);
assert.deepEqual(state(m), state(plain));
assert.equal(m._dct3_web_wrrange_count(), 0);
assert.equal(m._dct3_web_lcdlog_w(), writes);
assert(m._dct3_web_lcd_writes() > writes);
m._dct3_web_wrrange_on(data, 1);
m._dct3_web_lcdlog_on(1);
assert.equal(m._dct3_web_warm_reset(), 0);
m._dct3_web_run(steps);
assert(m._dct3_web_lcdlog_w() > 0);
assert.equal(m._dct3_web_wrrange_count(), dataWords().length);
console.log('PASS browser port capture, detach and warm reset, ' + words.length + ' corresponding events');
