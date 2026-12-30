// Stock 3310 NHM-5 v5.79. Run through tools/safe_run.sh with a web
// build without preloaded MCU firmware and playwright-core installed.
import assert from 'node:assert/strict';
import { parseArgs } from 'node:util';
import { arm, firmware, readSoftkey } from './rtc_alarm_fixture.mjs';
import { checkHandsets } from './browser_handset.mjs';

const { values } = parseArgs({ options: {
  'web-build': { type: 'string', default: 'web' },
  layout: { type: 'string', default: 'both' },
  replay: { type: 'boolean', default: false },
  firmware: { type: 'string', default: firmware },
}});

// Record the state at power-on before the shell submits its first CPU
// budget. Both layouts retain their own power polling and key handlers.
function observe() {
  if (new URLSearchParams(location.search).has('powerOnAfterMs'))
    window.DCT3_REPLAY_BTS_RAND = crypto.getRandomValues(new Uint8Array(16));
  Object.defineProperty(window, 'DCT3Power', {
    configurable: true,
    set(api) {
      Object.defineProperty(window, 'DCT3Power', { value: api });
      const bind = api.bind;
      api.bind = (mod, core, shutdown, wake) => {
        const starts = [], cuts = [];
        const budgets = [];
        for (const name of ['run', 'runCyc']) {
          const run = core[name];
          core[name] = n => {
            if (budgets.length < 61) budgets.push([name, n]);
            return run(n);
          };
        }
        window.bootBudgets = budgets;
        window.replayInputBound = !!window.DCT3_REPLAY_BTS_RAND &&
          mod.replayBtsRand === window.DCT3_REPLAY_BTS_RAND;
        const clock = () => [mod._dct3_web_rtc_now(), core.step(), mod._dct3_web_ccont_lines()];
        window.phoneState = () => ({
          starts, cuts, clock: clock(), off: core.poweredOff(),
          battery: [core.getBattery(), document.querySelector('#sl-battery').valueAsNumber,
                    Number(document.querySelector('#out-battery').textContent)],
          bank: Array.from(mod.HEAPU8.subarray(core.fb() + 5 * 84, core.fb() + 6 * 84))
        });
        return bind(mod, core, () => { cuts.push(clock()); shutdown(); },
                    () => { starts.push(clock()); wake(); });
      };
    }
  });
}

// Loading the hour and minute preserves seconds. Pin the cold seed
// for both paths so that the mobile layout can run at any host time.
const query = values.replay ? { rtcSeconds: 45296, powerOnAfterMs: 1000 } : { rtcSeconds: 0 };
await checkHandsets({ ...values, query, per: 48 }, async ({ page, advance }) => {
  async function sample(keys) {
    await advance(keys);
    const { bank, ...state } = await page.evaluate(() => window.phoneState());
    const pixels = Buffer.from(Array.from({ length: 8 * 84 }, (_, i) =>
      bank[i % 84] & (1 << Math.floor(i / 84)) ? 0 : 255));
    state.key = readSoftkey(pixels);
    return state;
  }

  assert.equal(await page.evaluate(() => window.replayInputBound), values.replay);
  const cold = await page.evaluate(() => window.phoneState());
  const [rtc, step] = cold.clock;
  assert.deepEqual(cold.battery, [0x244, 0x244, 0x244], '3310 battery and both controls');
  assert.deepEqual([rtc, step], [query.rtcSeconds, 0], 'cold seed before the first instruction');
  // The first callback sets the timestamp. The next second comes solely
  // from 60 display timestamps, regardless of host execution speed.
  await advance('wait@61');
  const requests = await page.evaluate(() => window.bootBudgets);
  assert.deepEqual(requests, Array.from({ length: 60 }, () => ['runCyc', 216667]));
  assert.equal((await sample('wait@1059')).key, 'Menu');
  const keys = arm.replace(/\bmenu\b/g, 'soft1').replace(/\bc\b/g, 'soft2');
  assert.equal((await sample(keys)).key, 'Menu');
  const power = page.locator('#btn-power');
  await power.dispatchEvent('mousedown');
  await advance('wait@155');
  await power.dispatchEvent('mouseup');
  if (values.replay) {
    // Observe the standby interval before the alarm.
    async function waitForKey(key) {
      for (let i = 0; i < 48; ++i) {
        const state = await sample('wait@30');
        if (state.starts.length && state.key === key) return state;
      }
      assert.fail('Missing ' + key + ' after the scheduled power-on');
    }
    const active = await waitForKey('Menu');
    assert.equal(active.off, 0);
    assert.deepEqual(active.battery, cold.battery, 'power key retains battery');
    assert.equal(active.cuts.length, 1);
    assert.deepEqual(active.starts, [[active.cuts[0][0] + 1, 0, 0x10]]);
    assert.ok(active.clock[0] > active.starts[0][0] && active.clock[0] < 25260);
    const ringing = await waitForKey('Snooze');
    assert.deepEqual(ringing.starts, active.starts, 'no second power-on');
    assert.ok(ringing.clock[0] >= 25260 && ringing.clock[0] < 25320);
    assert.equal(ringing.off, 0);
    return '3310 fixed 12:34:56 seed, one second on battery, Menu and 07:01 ringing';
  }
  // The shutdown animation can outlast the press by several seconds.
  // Check the stopped CPU only after the firmware cuts the regulator.
  let cut;
  for (let i = 0; i < 12; i++) {
    cut = await sample('wait@30');
    if (cut.off) break;
  }
  assert.ok(cut.off, 'firmware did not switch the phone off');
  const off = await sample('wait@120');
  assert.ok(off.off, 'regulator did not stay off');
  assert.equal(off.clock[1], cut.clock[1], 'ARM ran while powered off');
  assert.ok(off.clock[0] > cut.clock[0], 'RTC stalled while powered off');
  assert.deepEqual(off.starts, []);
  const alarm = await sample('wait@1220');
  // 07:01:00, before instruction one, with CCONT INT4/5/7 pending.
  assert.deepEqual(alarm.starts, [[7 * 3600 + 60, 0, 0xb0]]);
  assert.equal(alarm.key, 'Snooze');
  assert.deepEqual(alarm.battery, cold.battery, 'alarm retains battery');
  assert.equal((await sample('soft2@105')).key, 'Yes');
  const declined = await sample('soft2@180 wait@480');
  assert.ok(declined.off, 'declining activation left the phone on');
  assert.deepEqual(declined.starts, alarm.starts);
  return '3310 07:01 key-free wake, Snooze, declined activation and power-off';
}, observe);
