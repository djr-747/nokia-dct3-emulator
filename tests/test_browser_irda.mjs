// Offline Chromium check. Requires playwright-core, the two stock images,
// a matching factory EEPROM and a web build without preloaded firmware.
// Run through tools/safe_run.sh. No file or request goes to the network.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { parseArgs } from 'node:util';
import { image } from './irda_handsets.mjs';
import { checkHandsets } from './browser_handset.mjs';

const { values } = parseArgs({ options: {
  'web-build': { type: 'string', default: 'web' },
  layout: { type: 'string', default: 'both' },
  'menu-only': { type: 'string' },
  firmware: { type: 'string', default: 'firmware/8210/NSM-3/v5.31/Nokia 8210 NSM-3 v5.31 A.fls' },
  eeprom: { type: 'string', default: 'firmware/8210/NSM-3/nvram/factory-default.bin' },
  other: { type: 'string', default: 'firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls' }
}});
// --menu-only MODEL checks the displayed shortcut without a transfer.
const menuOnly = values['menu-only'];
const { firmware, eeprom, digits } = image(menuOnly ?? '8210');
if (menuOnly) Object.assign(values, { firmware, eeprom });
const card = Buffer.from('BEGIN:VCARD\r\nVERSION:2.1\r\nN:Ava\r\nTEL:5550100\r\nEND:VCARD\r\n');

await checkHandsets(values, async ({ page, advance, mobile, files }) => {
  for (const key of ['irda-peer.js', 'irda-port.js', 'irda-ui.js'])
    assert.match(files[key], /\.[a-f0-9]{12}\.js$/);
  const control = id => page.locator('[data-ir="' + id + '"]');
  const status = () => control('status').textContent();
  const send = buffer => control('file').setInputFiles({ name: 'example.vcf', mimeType: 'text/vcard', buffer });
  const tray = page.locator('#irda');
  await tray.locator('summary').press('Enter');
  await control('listen').press('Enter');
  assert.match(await status(), /Listening/);
  await control('stop').click();
  assert.match(await status(), /cancelled/);
  await send(Buffer.alloc(4097));
  assert.match(await status(), /4 KiB/);
  await send(Buffer.from('invalid'));
  await page.waitForFunction(() => document.querySelector('[data-ir=status]').textContent.includes('one vCard'));
  await send(card);
  await page.waitForFunction(() => document.querySelector('[data-ir=status]').textContent.includes('Waiting'));
  const shortcut = 'Menu then ' + digits.replace(' ', ' then ') + ' on the phone.';
  assert.ok((await status()).includes(shortcut), 'expected ' + shortcut);
  if (menuOnly) return menuOnly + ' infrared ' + shortcut;
  await advance('wait@590 soft1 9 wait@172');
  assert.match(await status(), /Card sent/);
  await advance('soft1 down soft1 soft1 soft1 wait@162');
  await control('listen').click();
  await advance('soft1 soft1 down down down down down soft1 wait@90 wait@180');
  assert.match(await status(), /Contact received/);
  const ready = page.waitForEvent('download');
  await control('save').click();
  const download = await ready;
  assert.equal(download.suggestedFilename(), 'contact.vcf');
  assert.deepEqual(readFileSync(await download.path()), card);
  assert.ok(await tray.evaluate(t => t.scrollWidth <= t.clientWidth + 1));
  // Cut the regulator with a listener attached. Waking the handset
  // must leave the peer closed until the user asks for a new transfer.
  await control('listen').click();
  const power = page.locator('#btn-power');
  await power.dispatchEvent('mousedown');
  await advance('wait@180');
  await power.dispatchEvent('mouseup');
  await advance('wait@300');
  assert.equal(await tray.isVisible(), false);
  assert.equal(await control('save').getAttribute('href'), null);
  await power.dispatchEvent('mousedown');
  await advance('wait@70');
  await power.dispatchEvent('mouseup');
  await tray.locator('summary').press('Enter');
  assert.equal(await status(), '');
  await control('listen').click();
  assert.match(await status(), /Listening/);
  await page.locator('#fw-file').setInputFiles(values.other);
  await tray.waitFor({ state: 'hidden', timeout: 60000 });
  assert.deepEqual(await tray.evaluate(t =>
    [t.hidden, t.clientWidth, t.clientHeight, t.querySelector('a').getAttribute('href')]),
    [true, 0, 0, null]);
  if (mobile) assert.equal(await page.evaluate(() => window.dct3.mod._dct3_web_irda_capacity()), 0);
  return '8210 vCard, cancel, validation, power cycle, 3310 board change';
});
