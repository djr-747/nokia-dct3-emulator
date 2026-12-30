// Softkeys occupy the bottom eight LCD rows on the factory English images.
// Both the alarm animation and network name can change above these rows.
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';

export function softkeyDigest(pixels) {
  return createHash('sha256').update(pixels).digest('hex').slice(0, 12);
}

export const naviMenu = 'a7788db27b68';

// standby and first menu page, grouped by the rendered labels and font
const layouts = [
  // Menu to Select
  ['3210 3310 3315 3330 3395 5110 5110i 5130 5190 5510', 84, 48, naviMenu, '66ae27c2c2bd'],
  // Menu / Names to Select / Exit
  ['5210 6110 6130 6150 6190 8210 8250 8290 8810 8850 8855 8890', 84, 48, '68722bf711d0', '76db2168282a'],
  ['6210 6250', 96, 60, 'd0832e0e80a1', '25ac1632001d'],
  ['2100 3410', 96, 65, 'b6211b6c2955', 'd5cc50388956'],
  ['3350 3610', 96, 65, '9c7ddc5a137a', '315aea47b3a1'],
  // Menu / Names to Write / Exit
  ['7110', 96, 65, '0da9651bc00a', 'ed4cd90e7596'],
];

export function checkPowerSoftkeys(model, boot, restart, opened) {
  const layout = layouts.find(([models]) => models.split(' ').includes(model));
  assert.ok(layout, 'No softkey reference for ' + model);
  const [, width, height, standby, firstPage] = layout;
  const header = 'P5\n' + width + ' ' + height + '\n255\n';
  function strip(pgm) {
    assert.equal(pgm.length, header.length + width * height, model + ' LCD size');
    assert.equal(pgm.subarray(0, header.length).toString(), header, model + ' LCD format');
    return softkeyDigest(pgm.subarray(-width * 8));
  }
  assert.equal(strip(boot), standby, model + ' standby before power off');
  assert.equal(strip(restart), standby, model + ' standby after power on');
  assert.equal(strip(opened), firstPage, model + ' first menu page');
}
