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
const sim = JSON.parse(module.FS.readFile('/third_party/swsim/gsm.json', { encoding: 'utf8' }));
assert.ok(sim && typeof sim === 'object');
for (const path of ['/fw.fls', '/firmware/dsp/rom4/program.be16',
    '/firmware/dsp/rom6/program.be16', '/firmware/dsp/rom4/drom.txt',
    '/firmware/dsp/rom6/drom.txt']) {
    assert.throws(() => module.FS.stat(path), undefined, `unexpected bundled image: ${path}`);
}
const boot = module.cwrap('dct3_web_boot', 'number', []);
assert.equal(boot(), -1, 'missing firmware must be reported, not replaced with a fake boot');
console.log('firmware-free web module: instantiate, embedded SIM JSON, no bundled images, missing-image error PASS');
