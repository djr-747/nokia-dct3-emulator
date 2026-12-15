#!/usr/bin/env node
// Optional, offline browser test. Run after a firmware-free web build with
// playwright-core + Chromium and the pinned 3310 in the local firmware store.
// Route all requests directly to an allowlist. Nothing listens on a port.
import {strict as assert} from 'node:assert';
import {execFileSync} from 'node:child_process';
import {readFileSync, realpathSync} from 'node:fs';
import {createRequire} from 'node:module';
import {join, sep} from 'node:path';
import {fileURLToPath} from 'node:url';

const {chromium} = createRequire(import.meta.url)('playwright-core');
const root = fileURLToPath(new URL('../', import.meta.url));
const web = join(root, 'web');
const origin = 'https://sim.test';
const firmware = join(root, 'firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls');
const legacy = readFileSync(join(root, 'tests/fixtures/sim/legacy-boot.fixture'));
const mobileLegacy = readFileSync(join(root, 'tests/fixtures/sim/legacy-raw.fixture'));
const browser = await chromium.launch({
  headless:true, executablePath:process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE_PATH || undefined
});
const errors = [];

async function routeLocal(route) {
  const url = new URL(route.request().url());
  if (url.origin !== origin || route.request().method() !== 'GET') return route.abort();
  if (url.pathname === '/fixture.fls') return route.fulfill({path:firmware});
  const name = decodeURIComponent(url.pathname);
  if (!/\.(?:html|js|css|wasm|json|png|svg|webp|jpe?g|ico|woff2?)$/i.test(name))
    return route.fulfill({status:404});
  let file;
  try { file = realpathSync(join(web, name)); }
  catch { return route.fulfill({status:404}); }
  if (!file.startsWith(web + sep)) return route.abort();
  return route.fulfill({path:file});
}
const sim = (page, id) => page.locator('[data-sim="' + id + '"]');
async function text(page, id, part) {
  await page.waitForFunction(([key, expected]) =>
    document.querySelector('[data-sim="' + key + '"]')?.textContent.includes(expected), [id, part]);
}
async function click(page, id) {
  await sim(page, id).click();
  await page.waitForFunction(() => !document.querySelector('[data-sim="new"]').disabled);
}
async function saveAs(page, name, message = 'Saved ' + name) {
  await sim(page, 'name').fill(name);
  await click(page, 'copy');
  await text(page, 'message', message);
}
async function download(page) {
  const result = page.waitForEvent('download');
  await click(page, 'export');
  const file = await result;
  assert.match(file.suggestedFilename(), /\.d3sim$/);
  const path = await file.path();
  assert.ok(path);
  return {bytes:readFileSync(path), info:execFileSync(join(root, 'build/sim_card'),
    ['info', path], {encoding:'utf8'})};
}
// The mobile shell used an IndexedDB binary value. Exercise that path
// independently of the base64 save used by the older desktop shell.
async function mobileOriginal(page, seed = null) {
  return page.evaluate(data => new Promise((resolve, reject) => {
    const open = indexedDB.open('dct3-nvram', 1);
    open.onupgradeneeded = () => open.result.createObjectStore('nvram');
    open.onerror = () => reject(open.error);
    open.onsuccess = () => {
      const db = open.result;
      const tx = db.transaction('nvram', data ? 'readwrite' : 'readonly');
      const store = tx.objectStore('nvram');
      if (data) store.add(Uint8Array.from(atob(data), c => c.charCodeAt(0)), 'dct3_swsim_v1');
      const read = store.get('dct3_swsim_v1');
      tx.onabort = () => reject(tx.error);
      tx.oncomplete = () => {
        db.close();
        resolve(read.result && btoa(String.fromCharCode(...read.result)));
      };
    };
  }), seed);
}
async function open(context, mobile) {
  const page = await context.newPage();
  page.setDefaultTimeout(15000);
  page.on('pageerror', e => errors.push(e.message));
  page.on('dialog', d => d.accept());
  if (mobile) {
    await page.setViewportSize({width:390, height:844});
    await page.addInitScript(() => {
      window.DCT3_SKIP_WELCOME = true;
      window.DCT3_DEFAULT_FW = '/fixture.fls';
    });
  }
  await page.goto(origin + (mobile ? '/next/index.html' : '/index.html') + '?rom6identity=off');
  if (!mobile) {
    await page.waitForFunction(() => document.querySelector('#status')?.textContent.includes('Choose a firmware'));
    await page.locator('#fw-file').setInputFiles(firmware);
  }
  await page.waitForFunction(() => document.querySelector('[data-sim="state"]')?.textContent.length);
  const tray = page.locator('#sim-tray');
  if (!await tray.evaluate(el => el.open)) await tray.locator('summary').click();
  const persist = page.locator(mobile ? '#chk-persist' : '#chk-persist-eeprom');
  if (await persist.isChecked()) await persist.evaluate(el => el.click());
  return page;
}

try {
  const context = await browser.newContext({acceptDownloads:true, serviceWorkers:'block'});
  await context.route('**/*', routeLocal);
  await context.addInitScript(value => localStorage.setItem('dct3_swsim_v1', value),
                              legacy.toString('base64'));
  const first = await open(context, false);
  await sim(first, 'list').selectOption('/Classic SIM');
  await click(first, 'load');
  await saveAs(first, 'Recovered');
  assert.equal(await first.evaluate(() => localStorage.getItem('dct3_swsim_v1')),
               legacy.toString('base64'));
  await sim(first, 'profile').selectOption('Telstra');
  await click(first, 'new');
  await saveAs(first, 'Desktop');
  await saveAs(first, 'Desktop', 'taken');
  const telstra = await download(first);
  assert.match(telstra.info, /toolkit=Telstra/);
  const raw = mobileLegacy.toString('base64');
  assert.equal(await mobileOriginal(first, raw), raw);
  const second = await open(context, true);
  await text(second, 'state', 'Desktop');
  assert.match((await download(second)).info, /toolkit=Telstra/);
  await sim(second, 'list').selectOption('/Mobile SIM');
  await click(second, 'load');
  await saveAs(second, 'Recovered mobile');
  assert.equal(await mobileOriginal(second), raw);
  await click(second, 'toggle');
  await text(second, 'state', 'removed');
  await click(second, 'toggle');
  await text(second, 'toggle', 'Remove');
  await sim(second, 'profile').selectOption('Optus');
  await click(second, 'new');
  await saveAs(second, 'Mobile');
  const optus = await download(second);
  assert.match(optus.info, /toolkit=Optus/);
  assert.notDeepEqual(optus.bytes, telstra.bytes);
  const upload = data => sim(first, 'file').setInputFiles({
    name:'Transfer.d3sim', mimeType:'application/octet-stream', buffer:data});
  await upload(optus.bytes.subarray(0, 120));
  await text(first, 'message', 'rejected');
  await text(first, 'state', 'Desktop');
  await upload(optus.bytes);
  await text(first, 'state', 'Optus');
  await saveAs(first, 'Transfer');
  await sim(first, 'list').selectOption('Desktop');
  await click(first, 'load');
  await text(first, 'state', 'Desktop');
  assert.match((await download(first)).info, /toolkit=Telstra/);

  // Change the card from a second tab. The older view must stay exportable.
  await sim(second, 'list').selectOption('Desktop');
  await click(second, 'load');
  assert.equal(await second.evaluate(() => window.dct3SetOperatorName('Other tab')), true);
  await click(second, 'save');
  await click(first, 'save');
  await text(first, 'message', 'another tab');
  await saveAs(first, 'Still mine');
  assert.deepEqual(errors, []);
  console.log('PASS classic/mobile cards, legacy recovery, file transfer, failed load, live tray and tab conflicts');
} catch (err) {
  for (const page of browser.contexts().flatMap(ctx => ctx.pages())) {
    console.error(page.url(), await page.locator('#sim-tray, #status, #err-banner').allTextContents());
  }
  console.error(errors);
  throw err;
} finally {
  await browser.close();
}
