// This synthetic NHM-5 image selects the 3310 v5.79 hardware profile.
// It contains only the short ARM program below. No handset files needed.
import assert from 'node:assert/strict';
import { nhm5Program } from './nhm5_program.mjs';
import { createRequire } from 'node:module';
import { resolve } from 'node:path';

const web = resolve(process.argv[2] || 'web');
const factory = createRequire(import.meta.url)(resolve(web, 'dct3.js'));

function fixture(mask) {
  const program = nhm5Program();
  const { image, emit, ccont: write } = program;
  write(7, 3);              // ADC trigger control must preserve seconds.
  write(11, 0);
  write(12, 0x87);          // Set 07:00:59.
  write(11, 1);
  write(12, 7);             // Wake at 07:01.
  write(15, mask);
  write(5, 0);              // Regulator off.
  const cut = program.words;
  emit(0xeafffffe);         // Branch to self if power is still on.
  return { image, cut };
}

async function run(driver) {
  const m = await factory({ locateFile: name => resolve(web, name) });
  const masked = driver === 'masked' || driver === 'key';
  const { image, cut: words } = fixture(masked ? 0xd7 : 0x57);
  const setenv = m.cwrap('dct3_web_setenv', null, ['string', 'string']);
  setenv('RTC_SYSTEM_TIME', '1');
  setenv('RTC_SYSTEM_TIME_SECONDS', '59');
  m.FS.writeFile('/fw.fls', image);
  assert.equal(m._dct3_web_boot(), 0);
  // Count the program relative to its entry. Builds may use different
  // MAD reset pages before the first flash fetch (R15 leads by a word).
  const entry = 0x200000 + 0x40 + 4;
  while (m._dct3_web_pc() !== entry && m._dct3_web_step() < 1024) m._dct3_web_run(1);
  assert.equal(m._dct3_web_pc(), entry, 'reached the synthetic program');
  const cut = m._dct3_web_step() + words;
  if (driver === 'cycles') m._dct3_web_run_cycles(4096);
  else m._dct3_web_run(128);
  const stopped = m._dct3_web_cycles();
  function parked() {
    assert.equal(m._dct3_web_powered_off(), 1);
    assert.equal(m._dct3_web_step(), cut, 'executed past shutdown');
    assert.equal(m._dct3_web_cycles(), stopped);
  }
  parked();
  m._dct3_web_run(1024);
  parked();
  assert.equal(m._dct3_web_rtc_now(), 25259);
  if (driver === 'key') {
    // A raw WASM client drives the power line directly. The release
    // ending the shutdown press cannot itself start the handset.
    m._dct3_web_power(0);
    parked();
    m._dct3_web_run_cycles(13_000_000 * 7 + 6_500_000);
    parked();
    m._dct3_web_power(1);
    assert.equal(m._dct3_web_powered_off(), 0, 'direct power-key restart');
    assert.equal(m._dct3_web_step(), 0);
    assert.equal(m._dct3_web_cycles(), 0);
    assert.equal(m._dct3_web_rtc_now(), 25266);
    m._dct3_web_power(0);
    console.log('PASS RTC direct power key');
    return;
  }
  if (driver === 'cycles') {
    m._dct3_web_run_cycles(13000000);
  } else {
    assert.equal(m._dct3_web_advance_off(999), 0);
    parked();
    assert.equal(m._dct3_web_advance_off(1), masked ? 0 : 1);
  }
  assert.equal(m._dct3_web_rtc_now(), 25260);
  assert.equal(m._dct3_web_ccont_lines() & 0x80, 0x80);
  if (masked) {
    parked();
  } else {
    assert.equal(m._dct3_web_step(), 0);
    assert.equal(m._dct3_web_cycles(), 0);
    assert.equal(m._dct3_web_powered_off(), 0);
    assert.equal(m._dct3_web_ccont_lines() & 2, 0);
  }
  console.log('PASS RTC short boot', driver);
}

for (const driver of ['page', 'cycles', 'masked', 'key']) await run(driver);

// POWER_ON_AFTER_MS overrides time supplied by a host only once, at the
// first cut. Each interface must land at the same battery and CPU state.
async function replay(driver, delay, expected, alarm) {
  const m = await factory({ locateFile: name => resolve(web, name) });
  const setenv = m.cwrap('dct3_web_setenv', null, ['string', 'string']);
  setenv('RTC_SYSTEM_TIME', '1');
  setenv('RTC_SYSTEM_TIME_SECONDS', '45299');
  setenv('POWER_ON_AFTER_MS', delay);
  m.FS.writeFile('/fw.fls', fixture(0x57).image);
  if (expected === null) {
    assert.equal(m._dct3_web_boot(), -8, 'invalid delay ' + delay);
    return;
  }
  assert.equal(m._dct3_web_boot(), 0);
  assert.equal(m._dct3_web_rtc_now(), 45299, 'fixed cold clock');
  m._dct3_web_run(1024);
  assert.equal(m._dct3_web_powered_off(), 1);
  assert.equal(m._dct3_web_rtc_now(), 25259);
  if (driver === 'page') assert.equal(m._dct3_web_advance_off(86399999), 1);
  if (driver === 'cycles') m._dct3_web_run_cycles(1);
  if (driver === 'steps') m._dct3_web_run(1);
  assert.equal(m._dct3_web_powered_off(), 0);
  assert.equal(m._dct3_web_step(), 0);
  assert.equal(m._dct3_web_cycles(), 0);
  assert.equal(m._dct3_web_rtc_now(), expected);
  assert.equal(!!(m._dct3_web_ccont_lines() & 0x80), alarm);
  if (!alarm) {
    m._dct3_web_run(1024);
    assert.equal(m._dct3_web_powered_off(), 1);
    assert.equal(m._dct3_web_advance_off(0), 0, 'consumed key replayed');
  }
}

for (const driver of ['page', 'cycles', 'steps']) {
  await replay(driver, '0', 25259, false);
  await replay(driver, '750', 25259, false);
  await replay(driver, '1000', 25260, true);
  await replay(driver, '4294967295', 25260, true);
}
for (const text of ['4294967296', '-1', '1.5', '5x'])
  await replay('page', text, null);
console.log('PASS fixed clock and replay at all three WebAssembly boundaries');
