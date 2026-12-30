// Factory images for the stock firmware power and alarm checks.
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { readdirSync, readFileSync } from 'node:fs';
import { join } from 'node:path';

export const { models } = JSON.parse(readFileSync('tools/factory_eeprom.json', 'utf8'));

export function fixture(model) {
  assert.ok(Object.hasOwn(models, model), 'Unknown model ' + model);
  const { product, version, sha256, flash_sha256 } = models[model];
  // NHM-5 uses one flash and separate factory settings for the two variants.
  const folder = join('firmware', model === '3315' ? '3310' : model, product, 'v' + version);
  const digest = file => createHash('sha256').update(readFileSync(file)).digest('hex');
  const image = readdirSync(folder).filter(f => f.endsWith('.fls')).find(
    file => digest(join(folder, file)) === flash_sha256);
  assert.ok(image, 'Missing ' + model + ' ' + product + ' v' + version + ' fixture');
  const eeprom = join('firmware', model, product, 'nvram/factory-default.bin');
  assert.equal(digest(eeprom), sha256, 'Factory EEPROM for ' + model);
  const base = join('firmware', model, product, 'dsp', 'mu4');
  const mu4 = model === '5510' ? {
    dir: join(base, 'R060'), controller: join(base, 'U301_MSP430.bin'),
    mask: join(base, 'maskrom.bin'),
  } : null;
  return { flash: join(folder, image), eeprom, mu4 };
}
