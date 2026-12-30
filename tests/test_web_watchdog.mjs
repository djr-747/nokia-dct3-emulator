// A self-branch has no way out until the board resets it. After reset the
// program checks the hardware cause and requests a normal power-off.
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { resolve } from 'node:path';
import { nhm5Program, softwareRestartProgram } from './nhm5_program.mjs';

const web = resolve(process.argv[2] || 'web');
const factory = createRequire(import.meta.url)(resolve(web, 'dct3.js'));

function watchdogProgram(source) {
  const { image, emit, ccont } = nhm5Program();
  emit(0xe5d02001);          // LDRB r2, [r0, #1]   reset cause
  emit(0xe3520002);          // CMP r2, #2
  const feeds = { ccont: 4, mad: 2, cold: 0 };
  emit(0x0a000000 | feeds[source]); // BEQ shutdown
  if (source === 'ccont') ccont(5, 1);
  if (source === 'mad') {
    emit(0xe3a01001);        // MOV r1, #1
    emit(0xe5c01003);        // STRB r1, [r0, #3]   ASIC watchdog
  }
  emit(0xeafffffe);          // B .
  ccont(5, 0);               // shutdown
  emit(0xeafffffe);          // B .
  return image;
}

async function check(source, driver) {
  const m = await factory({ locateFile: name => resolve(web, name) });
  m.FS.writeFile('/fw.fls', watchdogProgram(source));
  assert.equal(m._dct3_web_boot(), 0);
  const cycles = 13_000_000 * (source === 'cold' ? 32 : 1);
  m._dct3_web_run(128);
  const pc = m._dct3_web_pc();
  assert.equal(m._dct3_web_powered_off(), 0);
  for (let i = 0; m._dct3_web_cycles() < cycles - 10000; i++) {
    assert.ok(i < 40, 'no progress in self-branch');
    const now = m._dct3_web_cycles();
    m._dct3_web_run_cycles(Math.min(13_000_000, cycles - 10000 - now));
    assert.ok(m._dct3_web_cycles() > now);
    assert.equal(m._dct3_web_pc(), pc, 'wait for the selected watchdog');
    assert.equal(m._dct3_web_powered_off(), 0);
  }
  if (driver === 'steps') m._dct3_web_run(20000);
  else m._dct3_web_run_cycles(20000);
  assert.equal(m._dct3_web_step(), 0, 'end the batch at reset');
  assert.equal(m._dct3_web_cycles(), 0);
  assert.equal(m._dct3_web_reset_total(), 0, 'no software reset reason');
  assert.equal(m._dct3_web_reset_request(), 0);
  assert.equal(m._dct3_web_powered_off(), 0);
  m._dct3_web_run(128);
  assert.equal(m._dct3_web_powered_off(), 1, 'rebooted with watchdog reset cause');
  console.log('PASS', source, driver, 'watchdog restart and clean shutdown');
}

async function softwareReset() {
  const m = await factory({ locateFile: name => resolve(web, name) });
  m.FS.writeFile('/fw.fls', softwareRestartProgram());
  assert.equal(m._dct3_web_boot(), 0);
  for (const [index, run] of [m._dct3_web_run, m._dct3_web_run_cycles].entries()) {
    run(1024);
    assert.equal(m._dct3_web_reset_total(), index + 1);
    assert.equal(m._dct3_web_reset_request(), 0);
    assert.equal(m._dct3_web_step(), 0);
    assert.equal(m._dct3_web_cycles(), 0);
    assert.equal(m._dct3_web_powered_off(), 0);
  }
  m._dct3_web_run(128);
  assert.equal(m._dct3_web_reset_total(), 2, 'no third software restart');
  assert.equal(m._dct3_web_powered_off(), 1, 'retained count reached two');
  console.log('PASS software reset cause and retained SRAM');
}

await softwareReset();
await check('ccont', 'cycles');
await check('mad', 'steps');
if (process.argv.includes('--cold')) await check('cold', 'cycles');
