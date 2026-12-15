// Web boot regression test — asserts the 3310 reaches a LIVE boot (not a blank/stuck
// screen). Runs the actual web build (web/dct3.js + .wasm + .data) headlessly under
// node, CYCLE-PACED exactly like the browser (dct3_web_run_cycles), and checks the
// firmware actually drove the LCD and reached the display dispatcher.
//
// Why this exists: a stale/incremental wasm (e.g. a header change that didn't trigger
// a .o rebuild → struct-layout mismatch across translation units) boots to a blank
// screen even though the source is fine. The native make-test is step-paced and can't
// see this; this test is the cycle-paced oracle. Run: `make webtest` (or
// `node tools/web_boot_test.mjs [webdir] [path-to-3310.fls]`).
//
// Pass criterion (a good live boot, from the known-good 629d5d9 baseline):
//   lcd_writes large (firmware is driving the PCD8544) AND the display dispatcher ran.
// Blank/stuck regression looks like lcd_writes≈2, disp==0.

import { createRequire } from 'module';
import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
const require = createRequire(import.meta.url);
const webDir = resolve(process.argv[2] || fileURLToPath(new URL('../web', import.meta.url)));
const firmware = process.argv[3] && readFileSync(process.argv[3]);
process.chdir(webDir);

const M = await (require(webDir + '/dct3.js'))();
const boot   = M.cwrap('dct3_web_boot', 'number', []);
const runCyc = M.cwrap('dct3_web_run_cycles', null, ['number']);
const ram    = M.cwrap('dct3_web_ram', 'number', ['number']);
const lcdw   = M.cwrap('dct3_web_lcd_writes', 'number', []);
const pcf    = M.cwrap('dct3_web_pc', 'number', []);

if (firmware) M.FS.writeFile('/fw.fls', firmware);
const radio = M._dct3_web_radio_status && M.cwrap('dct3_web_radio_status', 'string', []);
const rc = boot();
if (rc !== 0) { console.error(`FAIL: dct3_web_boot returned ${rc}`); process.exit(1); }

// ~260M cycles ≈ 20 s of phone time at 13 MHz, in browser-sized frames (216667 cyc).
for (let i = 0; i < 1200; i++) runCyc(216667);

const off = M._dct3_web_powered_off();
const lcd  = lcdw();
const disp = ram(0x11FD08);     // 3310 active display dispatcher id (0 = none ran)
const pc   = pcf();
const LCD_MIN = 1000;           // good boot draws thousands of LCD bytes; blank ≈ 2

console.log(`web boot: lcd_writes=${lcd} disp=${disp} PC=0x${pc.toString(16)}`);
if (lcd < LCD_MIN || disp === 0 || off) {
    console.error(`FAIL: web 3310 did not reach a live boot ` +
                  `(lcd_writes=${lcd}, minimum=${LCD_MIN}, disp=${disp}, powered_off=${off}).`);
    process.exit(1);
}
console.log('PASS: web 3310 reached a live boot.');

if (M._dct3_web_call_connected) {
    const frontier = M._dct3_web_dsp_frontier;
    const bootFrontier = frontier?.();
    if (frontier && !(bootFrontier > 0)) throw new Error('DSP worker did not advance at boot');
    if (radio) {
        const first = radio();
        if (first !== radio()) throw new Error('Radio observation changed state');
        const s = JSON.parse(first);
        if (!s.registered || s.state !== 'ready' || !(s.fn > 0) || !(s.tn < 8))
            throw new Error('Handset did not register on the live cell ' + first);
    }
    const incoming = M.cwrap('dct3_web_incoming_call', 'number', ['string']);
    if (!incoming('5551234')) throw new Error('BTS rejected the incoming call');
    const batch = () => runCyc(216667);
    for (let i = 0; i < 300; i++) batch();
    M._dct3_web_key(4, 3, 1); // 3310 Navi key
    for (let i = 0; i < 600 && !M._dct3_web_call_connected(); i++) batch();
    if (!M._dct3_web_call_connected()) throw new Error('BTS speech bearer never connected');

    // Let ringing and the answer-key tone finish, then measure fresh earpiece samples.
    for (let i = 0; i < 120; i++) batch();
    while (M._dct3_web_pcm_read(4096)) {}
    let total = 0, nonzero = 0;
    for (let i = 0; i < 120; i++) {
        batch();
        const n = M._dct3_web_pcm_read(4096);
        const base = M._dct3_web_pcm_ptr() >>> 1;
        for (const sample of M.HEAP16.subarray(base, base + n)) {
            if (sample !== 0) nonzero++;
        }
        total += n;
    }
    if (!M._dct3_web_call_connected() || M._dct3_web_powered_off() || !nonzero)
        throw new Error('Call dropped or earpiece stream remained silent');
    if (radio) {
        const s = JSON.parse(radio());
        if (!s.connected || !s.pages || !s.rach || !s.uplink || !s.speech || M._dct3_web_reset_total())
            throw new Error('Missing radio evidence for the answered call ' + JSON.stringify(s));
        console.log('PASS live HLE v2 radio', radio());
    }
    if (frontier && !(frontier() > bootFrontier)) throw new Error('DSP worker stalled during call');
    console.log(`PASS: connected call, ${nonzero}/${total} non-zero earpiece samples`);
}
