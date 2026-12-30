// 3310 NHM-5 v5.79, factory settings and SIM present. The Clock
// menu first asks for the current time (07:00), then the alarm (07:01).
import { softkeyDigest, naviMenu } from './handset_softkeys.mjs';

export const firmware = 'firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls';
export const clock = 'menu up up up menu';
export const arm = clock + ' menu@190 0 7 0 0 menu@135 menu@110 0 7 0 1 menu@160 c c';

// Only the softkey strip is stable while the alarm text and bells flash.
// Supply eight 84-pixel rows with black pixels at 0 and white at 255.
export function readSoftkey(pixels) {
  const hash = softkeyDigest(pixels);
  return { [naviMenu]: 'Menu', a2d1e4ec8896: 'Snooze', '1084012d88f8': 'Stop',
           '4760ee0f4670': 'Yes' }[hash] || hash;
}
