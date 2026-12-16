// Firmware-free module smoke test. This does not claim to boot a handset.
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { resolve } from 'node:path';
const require = createRequire(import.meta.url);
const web = resolve(process.argv[2] || 'web');
const factory = require(resolve(web, 'dct3.js'));
const module = await factory();
assert.equal(typeof module.cwrap, 'function');
assert.equal(typeof module.FS.readFile, 'function');
for (const key of ['new', 'save', 'load', 'writes', 'profile', 'pending', 'network'])
    assert.equal(typeof module['_dct3_web_sim_' + key], 'function');
for (const path of ['/fw.fls', '/firmware/sim', '/firmware/dsp/rom4/program.be16',
    '/firmware/dsp/rom6/program.be16', '/firmware/dsp/rom4/drom.txt',
    '/firmware/dsp/rom6/drom.txt']) {
    assert.throws(() => module.FS.stat(path), undefined, `unexpected bundled image: ${path}`);
}
for (const key of ['radio_status', 'incoming_call', 'incoming_call_audio', 'outgoing_call_audio', 'incoming_sms', 'call_connected',
                   'mu4_install', 'mu4_attached', 'mu4_begin', 'mu4_add', 'mu4_commit', 'mu4_cancel',
                   'mu4_stereo', 'mu4_pcm_rate', 'mu4_pcm_read', 'mu4_pcm_ptr', 'rf_monitor', 'rf_window', 'eeprom_overlay'])
    assert.equal(typeof module['_dct3_web_' + key], 'function');
assert.equal(module._dct3_web_mu4_attached(), 0);
assert.equal(module._dct3_web_incoming_call_audio(0, 0, 0), 0);
assert.equal(module._dct3_web_outgoing_call_audio(1, 0, 0), 0);
assert.equal(module._dct3_web_mu4_begin(1), 0);
assert.equal(module._dct3_web_mu4_commit(), 0);
assert.equal(module._dct3_web_mu4_pcm_read(), 0);
assert.equal(module._dct3_web_rf_window(0), 0);
assert.equal(module._dct3_web_rf_window(1), 0);
assert.deepEqual(JSON.parse(module.cwrap('dct3_web_radio_status', 'string', [])()), {});
const boot = module.cwrap('dct3_web_boot', 'number', []);
assert.equal(boot(), -1, 'missing firmware must be reported, not replaced with a fake boot');
console.log('firmware-free web module: instantiate, HLE v2 radio and native SIM APIs, no bundled images, missing-image error PASS');
