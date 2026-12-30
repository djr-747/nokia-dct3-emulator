import assert from 'node:assert/strict';
globalThis.window = {};
await import('../web/shells/pacing.js');

const { bind, ARM_HZ, BOOT_STEPS } = window.DCT3Pacing;
let steps = 0, cycles = 0, off = false;
const calls = [];
const core = {
  step: () => steps,
  cycles: () => cycles,
  poweredOff: () => off,
  run(n) { calls.push(['instructions', n]); steps += n; },
  runCyc(n) { calls.push(['cycles', n]); cycles += n; },
};
function expect(...amounts) {
  assert.deepEqual(calls.splice(0), amounts.map(n => ['cycles', n]));
}

// Neither a cold script nor a battery restart may consult the work clock.
// The first timestamp is the origin. A dropped frame is capped at 50 ms.
const script = bind(core, { limitFast: true, workClock() { assert.fail('host work clock'); } });
script.reset(true);
for (const time of [0, 16, 32, 100, 100, 120])
  assert.equal(script.frame(time, 1), true);
expect(208000, 208000, 650000, 260000);
script.reset();
script.frame(30000, 1);
script.frame(30010, 3);
expect(390000);

// A replay takes priority over boot, down to the final cycle. Target
// zero means unbounded. A completed target stays put across redraws.
cycles = 0;
for (let i = 0; i < 3; i++) script.frame(31000 + i, 1, 10000003);
script.frame(31003, 0.25, 0);
expect(10000000, 3, 10000000);

// An ordinary cold boot can spend 12 ms on chunks. Stop at the ready
// threshold and leave shutdown time entirely to the power controller.
let ms = 0;
const live = bind(core, { limitFast: true, workClock() { return ms += 4; } });
steps = 0;
assert.equal(live.frame(0, 1), true);
assert.deepEqual(calls.splice(0), Array(3).fill(['instructions', 250000]));
steps = BOOT_STEPS - 250000;
assert.equal(live.frame(100, 1), true);
assert.deepEqual(calls.splice(0), [['instructions', 250000]]);
assert.equal(live.frame(110, 1), false);
expect(130000);
live.frame(130, 2);
live.frame(160, 2);
live.frame(170, 1);
expect(200000, 200000, 120000, 200000, 200000, 200000, 130000);
steps = 0;
core.run = n => { calls.push(['instructions', n]); off = true; };
live.frame(180, 1);
assert.deepEqual(calls.splice(0), [['instructions', 250000]]);

// The mobile layout also supports builds with cycle budgets only.
const basic = bind({ runCyc: core.runCyc });
assert.equal(basic.frame(100, 1), false);
basic.frame(125, 2);
expect(ARM_HZ / 20);
console.log('PASS browser boot, paced frames, fast-forward, wake and cycle targets');
