// Offline Chromium check for 3310 NHM-5 v5.79. Run under tools/safe_run.sh
// with playwright-core and a web build without preloaded MCU firmware.
import assert from 'node:assert/strict';
import { parseArgs } from 'node:util';
import { checkHandsets } from './browser_handset.mjs';
import { firmware } from './rtc_alarm_fixture.mjs';

const { values } = parseArgs({ options: {
  'web-build': { type: 'string', default: 'web' },
  layout: { type: 'string', default: 'both' },
  firmware: { type: 'string', default: firmware },
} });

function observe() {
  Object.defineProperty(window, 'DCT3Power', {
    configurable: true,
    set(api) {
      Object.defineProperty(window, 'DCT3Power', { value: api });
      const bind = api.bind;
      api.bind = (mod, core, ...events) => {
        window.readSupply = () => ({
          battery: [core.getBattery(), document.querySelector('#sl-battery').valueAsNumber,
                    Number(document.querySelector('#out-battery').textContent)],
          step: core.step(),
        });
        return bind(mod, core, ...events);
      };
    },
  });
}

await checkHandsets(values, async ({ page, mobile, advance }) => {
  const sample = () => page.evaluate(() => window.readSupply());
  const cold = await sample();
  assert.equal(cold.step, 0);
  assert.deepEqual(cold.battery, Array(3).fill(mobile ? 704 : 580));
  await page.evaluate(() => {
    const slider = document.querySelector('#sl-battery');
    slider.valueAsNumber = 555;
    slider.dispatchEvent(new Event('input', { bubbles: true }));
  });
  const manual = Array(3).fill(555);
  assert.deepEqual((await sample()).battery, manual);
  await advance('wait@2');
  assert.ok((await sample()).step > 0);
  if (mobile) await page.evaluate(() => window.dct3.reboot());
  else await page.locator('#btn-reboot').dispatchEvent('click');
  const reloaded = await sample();
  assert.equal(reloaded.step, 0);
  assert.deepEqual(reloaded.battery, manual);
  return '3310 battery reading and manual selection across firmware reload';
}, observe);
