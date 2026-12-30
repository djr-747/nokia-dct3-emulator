// Offline Chromium handset harness. All requests stay inside the
// checkout. Run under tools/safe_run.sh with playwright-core installed.
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { readFileSync, realpathSync } from 'node:fs';
import { join, sep } from 'node:path';

const { chromium } = createRequire(import.meta.url)('playwright-core');

const origin = 'https://handset.test';
const web = realpathSync('web');

async function check(browser, values, mobile, test, observe) {
  const build = realpathSync(values['web-build']);
  const files = JSON.parse(readFileSync(join(build, 'asset-manifest.json'))).files;
  const layout = mobile ? 'next' : 'classic';
  const context = await browser.newContext({ serviceWorkers: 'block',
    viewport: { width: mobile ? 360 : 1320, height: 875 } });
  const errors = [];
  await context.route('**/*', route => {
    const url = new URL(route.request().url());
    if (url.origin !== origin || route.request().method() !== 'GET') return route.abort();
    if (url.pathname === '/fixture.fls') return route.fulfill({ body: readFileSync(values.firmware) });
    const name = decodeURIComponent(url.pathname.slice(1));
    // The C54x build preloads its DSP images in a separate local bundle.
    const dsp = files['dct3.data'] && [files['dct3.data'], 'dct3.data'].includes(name);
    const root = dsp || ['asset-manifest.json', 'dct3.js', 'dct3.wasm', ...Object.values(files)].includes(name)
      ? build : web;
    let path;
    try { path = realpathSync(join(root, name)); } catch { return route.fulfill({ status: 404 }); }
    return path.startsWith(root + sep) && (dsp || /\.(?:html|js|css|wasm|json|png|svg|webp|jpe?g|ico|woff2?)$/i.test(path))
      ? route.fulfill({ path }) : route.fulfill({ status: 404 });
  });
  await context.addInitScript(({ mobile, eeprom, per }) => {
    window.DCT3_SKIP_WELCOME = true;
    if (mobile) {
      window.DCT3_DEFAULT_FW = '/fixture.fls';
      if (eeprom) window.DCT3_FACTORY_EEPROM = { '8210': Uint8Array.from(atob(eeprom), b => b.charCodeAt(0)) };
    }
    // Advance the normal shell callback at 60 Hz, including the real
    // keypad scanner and power handling. Leave other animation alone.
    const raf = window.requestAnimationFrame.bind(window);
    let frame, time = 0;
    window.requestAnimationFrame = fn => {
      if (fn.name !== 'frame') return raf(fn);
      frame = fn;
      window.phoneRunning = true;
      return 1;
    };
    window.advancePhone = tokens => {
      for (const token of tokens.split(' ')) {
        const [key, frames = per] = token.split('@');
        if (key !== 'wait') {
          const button = document.querySelector('button[data-key="' + key + '"]');
          if (!button) throw Error('Missing phone key ' + key);
          for (const type of ['pointerdown', 'pointerup'])
            button.dispatchEvent(new PointerEvent(type, { pointerId: 2, bubbles: true, cancelable: true }));
        }
        for (let i = 0; i < frames; i++) {
          const next = frame;
          frame = null;
          if (!next) throw Error('Phone stopped during ' + token);
          next(time += 1000 / 60);
        }
      }
    };
  }, { mobile, per: values.per ?? 55, eeprom: values.eeprom && readFileSync(values.eeprom, 'base64') });
  if (observe) await context.addInitScript(observe);
  const page = await context.newPage();
  page.on('pageerror', e => errors.push(e.message));
  page.on('dialog', d => d.accept());
  const advance = tokens => page.evaluate(keys => window.advancePhone(keys), tokens);
  try {
    page.setDefaultTimeout(12000);
    const url = new URL((mobile ? '/next/' : '/') + 'index.html', origin);
    if (values.query) url.search = new URLSearchParams(values.query);
    await page.goto(url.href);
    if (!mobile) {
      await page.waitForFunction(() => document.querySelector('#status').textContent.includes('Choose a firmware'));
      await page.locator('#fw-file').setInputFiles(values.firmware);
    }
    await page.waitForFunction(() => window.phoneRunning, null, { timeout: 60000 });
    if (!mobile && values.eeprom) {
      await page.locator('#eeprom-file').setInputFiles(values.eeprom);
      await page.waitForFunction(() => document.querySelector('#eeprom-file-name').textContent.includes('rebooting'));
    }
    const result = await test({ page, advance, layout, mobile, files });
    assert.deepEqual(errors, []);
    console.log('PASS', layout, result);
  } catch (error) {
    console.error(layout, errors.slice(0, 2), await page.evaluate(() =>
      ['status', 'fw-name', 'eeprom-file-name', 'irda'].map(id => document.getElementById(id)?.innerText?.slice(0, 240))));
    throw error;
  } finally {
    await context.close();
  }
}

export async function checkHandsets(values, test, observe) {
  assert.ok(['classic', 'next', 'both'].includes(values.layout));
  const browser = await chromium.launch({
    executablePath: process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE_PATH || undefined
  });
  try {
    if (values.layout !== 'next') await check(browser, values, false, test, observe);
    if (values.layout !== 'classic') await check(browser, values, true, test, observe);
  } finally {
    await browser.close();
  }
}
