// Run with a web build directory as the only argument. No handset dump is used.
// A synthetic NHM-5 MCU copies a two-store routine to SRAM, then executes it.
// Sample the same array and change indicator as both browser front ends.
import assert from 'node:assert/strict';
import {createRequire} from 'node:module';
import {resolve} from 'node:path';

const dir = resolve(process.argv[2] || 'web');
const create = createRequire(import.meta.url)(resolve(dir, 'dct3.js'));
process.chdir(dir);
const M = await create();
const flash = 0x200000;
const settings = 0x3d0000;
const target = 0x3fe000;

function fixture(addr, erase, initial) {
  const image = Buffer.alloc(0x200000, 0xff);
  const word = (offset, value) => image.writeUInt32BE(value, offset);
  word(0, 0x20650f59);                    // NHM-5 bus control
  word(0x3c, flash + 0x300);              // MCU directory and type pointer
  word(0x300, flash + 0x320);
  image.write('V 05.79\n30-09-03\nNHM-5\n\0', 0x320, 'ascii');
  image.writeUInt16BE(initial, addr - flash);
  image[settings - flash] = 0x6b;         // unaffected setting in another sector
  [
    0xe59f0028,                           // ldr r0, [pc, #40]  (CTRL3)
    0xe59f1028,                           // ldr r1, [pc, #40]  (NOR address)
    0xe3a02001, 0xe5c02000,               // mov r2, #1 / strb r2, [r0]
    0xe3a02000 | (erase ? 0x20 : 0x40),   // mov r2, #setup
    0xe3a03000 | (erase ? 0xd0 : 0x5a),   // mov r3, #confirmation or data
    0xe3a04601, 0xe28f5014,               // mov r4, #0x100000 / adr r5, routine
    0xe89501c0, 0xe88401c0,               // ldmia r5, {r6-r8} / stmia r4, {r6-r8}
    0xe1a0f004, 0xe1a00000,               // mov pc, r4 / nop
    0x20033, addr,
    0xe1c120b0, 0xe1c130b0, 0xeafffffe,   // strh r2, [r1] / strh r3, [r1] / b .
  ].forEach((v, i) => word(0x40 + 4 * i, v >>> 0));
  return image;
}

function check(addr, erase, initial, expected, changed) {
  M.FS.writeFile('/fw.fls', fixture(addr, erase, initial));
  assert.equal(M._dct3_web_boot_for_overlay(), 0);
  assert.equal(M._dct3_web_eeprom_off(), settings);
  assert.equal(M._dct3_web_eeprom_size(), flash + 0x200000 - settings);
  const ram = M._dct3_web_ram_ptr();
  const read = () => (M.HEAPU8[ram + addr] << 8) | M.HEAPU8[ram + addr + 1];
  const generation = M._dct3_web_eeprom_generation || M._dct3_web_eeprom_writes;
  assert.equal(generation(), 0);
  for (let i = 0; i < 256 && M._dct3_web_flash_cmds() < 2; ++i) M._dct3_web_run(1);
  assert.equal(M._dct3_web_flash_cmds(), 2, 'guest did not issue both stores');
  assert.equal(M._dct3_web_flash_last_addr(), addr);
  assert.equal(M._dct3_web_flash_programs(), erase ? 0 : 1);
  assert.equal(M._dct3_web_eeprom_writes(), !erase && addr >= settings ? 1 : 0);
  assert.equal(read(), initial);
  assert.equal(generation(), 0, 'pending operation saved too early');
  M._dct3_web_run_cycles(erase ? 6600000 : 1000);
  assert.equal(read(), expected);
  assert.equal(generation() !== 0, changed, 'wrong settings generation');
  const committed = generation();
  M._dct3_web_run_cycles(10000);
  assert.equal(generation(), committed);
  assert.equal(M._dct3_web_eeprom_writes(), !erase && addr >= settings ? 1 : 0);
  assert.equal(M.HEAPU8[ram + settings], 0x6b);
}

check(target, false, 0xffff, 0x005a, true);
check(target, false, 0x005a, 0x005a, false);
check(settings - 2, false, 0xffff, 0x005a, false);
check(target, true, 0x1234, 0xffff, true);
check(target, true, 0xffff, 0xffff, false);
assert.equal(typeof M._dct3_web_eeprom_generation, 'function');
console.log('NOR persistence passed for programmed, erased, unchanged and out-of-range words.');
