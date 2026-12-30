// Optional offline browser test. Requires a firmware-free web build,
// playwright-core and Chromium. Neither test image contains handset code.
import assert from 'node:assert/strict';
import {createRequire} from 'node:module';
import {realpathSync} from 'node:fs';
import {join, sep} from 'node:path';
import {fileURLToPath} from 'node:url';

const {chromium} = createRequire(import.meta.url)('playwright-core');
const web = realpathSync(fileURLToPath(new URL('../web', import.meta.url)));
const origin = 'https://settings.test';
const browser = await chromium.launch({
  executablePath:process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE_PATH || undefined
});

function fixture(serial) {
  const image = Buffer.alloc(serial ? 0x100000 : 0x200000, 0xff);
  image.writeUInt32BE(0x20650f59, 0);
  image.writeUInt32BE(0x200300, 0x3c);
  image.writeUInt32BE(0xeafffffe, 0x40);
  image.writeUInt32BE(0x200320, 0x300);
  image.write(serial ? 'V 05.30\n30-09-99\nNSE-1\n\0' : 'V 05.79\n30-09-03\nNHM-5\n\0', 0x320);
  return image;
}

async function check(mobile, serial) {
  const context = await browser.newContext({serviceWorkers:'block'});
  const image = fixture(serial);
  const model = serial ? '5110' : '3310';
  const label = (mobile ? 'next' : 'classic') + ' ' + model;
  await context.route('**/*', route => {
    const url = new URL(route.request().url());
    if (url.origin !== origin || route.request().method() !== 'GET') return route.abort();
    if (url.pathname === '/fixture.fls') return route.fulfill({body:image});
    if (url.pathname === '/asset-manifest.json') {
      const names = ['main.js','sim-cards.js','pcm.js','mu4.js','dct3.js','dct3.wasm'];
      return route.fulfill({json:{files:Object.fromEntries(names.map(n => [n,n]))}});
    }
    let file;
    try { file = realpathSync(join(web, decodeURIComponent(url.pathname))); }
    catch { return route.fulfill({status:404}); }
    return file.startsWith(web + sep) && /\.(?:html|js|css|wasm|json|png|svg|webp|jpe?g|ico|woff2?)$/i.test(file)
        ? route.fulfill({path:file}) : route.fulfill({status:404});
  });
  await context.addInitScript(({mobile, serial}) => {
    window.DCT3_SKIP_WELCOME = true;
    if (mobile) window.DCT3_DEFAULT_FW = '/fixture.fls';
    // Keep the synthetic guest parked. Test the live backing buffers
    // supplied to the real save code without adding test hooks to the app.
    window.requestAnimationFrame = () => 1;
    document.addEventListener('DOMContentLoaded', () => {
      const box = document.getElementById('chk-persist-eeprom');
      if (box) { box.checked = true; box.dispatchEvent(new Event('change')); }
    });
    Object.defineProperty(window, 'DCT3Nvram', {set(policy) {
      const bind = policy.bind;
      policy.bind = function(mod, core, options) {
        window.liveSettings = () => {
          const start = serial ? core.i2cEepromPtr() : core.ramPtr() + core.eepromOff();
          const size = serial ? core.i2cEepromSize() : core.eepromSize();
          return mod.HEAPU8.subarray(start, start + size);
        };
        window.pattern = i => (i ^ (i >>> 8) ^ (i >>> 16) ^ 0x39) & 255;
        // Advance one synthetic write counter on demand while the guest
        // is parked. Keep the real save handler and browser transaction.
        const counter = serial ? "i2cEepromWrites" : "eepromGeneration";
        let writes = 0;
        const controller = bind(mod, {...core, [counter]: () => core[counter]() + writes}, {
          ...options,
          store(...args) { return window.lastStore = options.store(...args); }
        });
        window.pollSettings = async changed => {
          if (changed) ++writes;
          window.lastStore = null;
          controller.poll();
          return window.lastStore;
        };
        const remember = controller.remember;
        controller.remember = () => { remember(); window.readyModel = core.model(); };
        return controller;
      };
      Object.defineProperty(window, 'DCT3Nvram', {value:policy});
    }, configurable:true});
  }, {mobile, serial});

  const page = await context.newPage();
  page.setDefaultTimeout(9000);
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  page.on('dialog', d => d.accept());
  try {
    const ready = () => page.waitForFunction(id => window.readyModel === id, model, {polling:60});
    await page.goto(origin + (mobile ? '/next/' : '/') + 'index.html?rom6identity=off');
    if (!mobile) {
      await page.waitForFunction(() => document.querySelector('#status')?.textContent.includes('Choose a firmware'),
                                 null, {polling:60});
      await page.locator('#fw-file').setInputFiles({name:'fixture.fls',mimeType:'application/octet-stream',buffer:image});
    }
    await ready();
    const length = await page.evaluate(() => {
      const bytes = window.liveSettings();
      for (let i = 0; i < bytes.length; ++i) bytes[i] = window.pattern(i);
      return bytes.length;
    });
    assert.equal(length, serial ? 2048 : 196608);
    if (!mobile) {
      const text = await page.evaluate(() => {
        const button = document.querySelector('#btn-save-eeprom');
        button.click();
        return button.textContent;
      });
      assert.equal(text, 'Saved ✓');
    }
    assert.equal(await page.evaluate(() => window.dct3SaveEeprom()), 'saved');
    assert.equal(await page.evaluate(() => window.dct3SaveEeprom({waitForStorage:true})), 'saved');
    await page.reload();
    await ready();
    assert.equal(await page.evaluate(() =>
      window.liveSettings().every((b, i) => b === window.pattern(i))), true, label);
    // Only reject writes to the handset settings store.
    await page.evaluate(mobile => {
      const proto = mobile ? IDBObjectStore.prototype : Storage.prototype;
      const method = mobile ? 'put' : 'setItem';
      const save = proto[method];
      proto[method] = function(...args) {
        if (mobile ? this.name === 'nvram' : /^dct3_(i2c)?eeprom_/.test(args[0]))
          throw new DOMException('Full', 'QuotaExceededError');
        return save.apply(this, args);
      };
      const bytes = window.liveSettings();
      bytes[bytes.length - 1] ^= 1;
    }, mobile);
    assert.equal(await page.evaluate(() => window.dct3SaveEeprom({waitForStorage:true})), 'error');
    if (mobile) {
      assert.match(await page.locator('#status').textContent(), /Could not save phone settings/);
    } else {
      assert.equal(await page.evaluate(() => {
        const button = document.querySelector('#btn-save-eeprom');
        button.click();
        return button.textContent;
      }), 'Save failed');
    }
    await page.reload();
    await ready();
    assert.equal(await page.evaluate(() =>
      window.liveSettings().every((b, i) => b === window.pattern(i))), true, label);
    if (mobile) {
      // Abort one real transaction. The next poll must retry the same
      // generation and save the changed bytes before the next reload.
      assert.equal(await page.evaluate(() => {
        const proto = IDBObjectStore.prototype;
        const put = proto.put;
        proto.put = function(...args) {
          if (this.name !== "nvram") return put.apply(this, args);
          proto.put = put;
          this.transaction.abort();
        };
        window.liveSettings()[0] ^= 1;
        return window.pollSettings(true);
      }), false);
      assert.equal(await page.evaluate(() => window.pollSettings(false)), true);
      assert.equal(await page.evaluate(() => window.pollSettings(false)), null);
      await page.reload();
      await ready();
      assert.equal(await page.evaluate(() => window.liveSettings().every((b, i) =>
        b === (window.pattern(i) ^ (i === 0 ? 1 : 0)))), true, label);
    }
    assert.deepEqual(errors, []);
    console.log(label, length, 'bytes, reload and rejected save PASS');
  } catch (error) {
    console.warn(label, errors, await page.evaluate(() => [document.querySelector('#status')?.textContent, window.readyModel]));
    throw error;
  } finally {
    await context.close();
  }
}

try {
  for (const mobile of [false,true])
    for (const serial of [true,false]) await check(mobile, serial);
} finally {
  await browser.close();
}
