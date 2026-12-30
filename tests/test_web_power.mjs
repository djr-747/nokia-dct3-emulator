import assert from 'node:assert/strict';
globalThis.window = {};
await import('../web/shells/power.js');

// Unspecified settings retain the layout's cold-boot policy. Explicit
// zero and a leading zero are decimal values. Reject before applying
// either setting if one is invalid.
const settings = [];
const core = {
  setEnv(k, v) { settings.push([k, v]); },
  boot() { settings.push('boot'); return 42; },
};
const { boot, settings: clockSettings } = window.DCT3Power;
assert.equal(clockSettings('?unrelated=on').scripted, false);
for (const arg of ['rtcSeconds=0', 'powerOnAfterMs=0', 'rtcSeconds=123&powerOnAfterMs=100'])
  assert.equal(clockSettings('?' + arg).scripted, true);
assert.equal(boot(core, '?unrelated=on'), 42);
assert.deepEqual(settings.splice(0), ['boot']);
boot(core, '?rtcSeconds=00008&powerOnAfterMs=0');
assert.deepEqual(settings.splice(0), [
  ['RTC_SYSTEM_TIME', '1'], ['RTC_SYSTEM_TIME_SECONDS', '8'],
  ['POWER_ON_AFTER_MS', '0'], 'boot',
]);
boot(core, '?rtcSeconds=0&powerOnAfterMs=4294967295');
assert.deepEqual(settings.splice(0), [
  ['RTC_SYSTEM_TIME', '1'], ['RTC_SYSTEM_TIME_SECONDS', '0'],
  ['POWER_ON_AFTER_MS', '4294967295'], 'boot',
]);
for (const arg of ['rtcSeconds=86400', 'rtcSeconds=', 'rtcSeconds=2&rtcSeconds=3',
                   'powerOnAfterMs=-1', 'rtcSeconds=0&powerOnAfterMs=4294967296',
                   'powerOnAfterMs=2.4', 'powerOnAfterMs=1e3'])
  assert.throws(() => boot(core, '?' + arg), RangeError);
assert.deepEqual(settings, []);

let off = false, elapsed = 0, deadline = Infinity;
const events = [];
const mod = {
  _dct3_web_advance_off(ms) {
    assert.equal(off, true);
    assert.ok(Number.isInteger(ms) && ms >= 0 && ms <= 0xffffffff);
    elapsed += ms;
    if (elapsed < deadline) return 0;
    off = false;
    events.push('alarm');
    return 1;
  },
  _dct3_web_warm_reset() {
    assert.ok(off);
    off = false;
    events.push('restart');
    return 0;
  },
};
const power = window.DCT3Power.bind(mod, {
  poweredOff: () => off, power: held => events.push(held),
}, () => events.push('save'), () => events.push('boot'));

// A keypad hold cannot park the browser before firmware cuts the supply.
power.button(true, 0);
assert.equal(power.poll(5000), false);
power.button(false);
assert.deepEqual(events.splice(0), [1, 0]);
off = true;
assert.equal(power.poll(5000.9), true);
power.button(false);
assert.equal(power.poll(5017.1), true);
assert.equal(power.poll(5016.7), true);
assert.equal(power.poll(5033.2), true);
assert.equal(elapsed, 33);
assert.ok(power.parked);
assert.deepEqual(events.splice(0), ['save']);

// A throttled tab may miss the whole matching minute. Poll exactly once
// for the elapsed interval and resume without generating a key event.
deadline = 60000;
assert.equal(power.poll(125000), false);
assert.equal(elapsed, 120000);
assert.equal(power.poll(126000), false);
assert.equal(power.parked, false);
assert.deepEqual(events.splice(0), ['alarm', 'boot']);

// The physical key accounts for the time since the last rendered frame.
deadline = Infinity;
off = true;
assert.equal(power.poll(127000), true);
power.button(true, 128040);
power.button(false);
assert.equal(elapsed, 121040);
assert.deepEqual(events.splice(0), ['save', 'restart', 'boot', 1, 0]);

// An explicit firmware load discards a parked host-time origin.
off = true;
assert.equal(power.poll(130000), true);
power.reset();
off = false;
assert.equal(power.poll(240000), false);
assert.equal(elapsed, 121040);
assert.deepEqual(events.splice(0), ['save']);
console.log('PASS browser RTC wake, shutdown, power button and reload');
