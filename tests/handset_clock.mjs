// Clock menu, power loss and alarm wake on stock firmware.
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { readFileSync } from 'node:fs';
import { join } from 'node:path';
import { softkeyDigest } from './handset_softkeys.mjs';

// Factory EEPROM versions from the same table as the power test.
// Compare only the clock digits and the bottom eight softkey rows. The
// network name, status icons and alarm animation change between frames.
const smallClock = {
  width: 84, height: 48, x: 51, y: 0, digits: 26,
  before: 'd4f7132bcd75', after: '00ece22d45e4', ringing: 'a944b022d19f',
};
const wideClock = {
  width: 96, height: 60, x: 70, y: 1, digits: 25,
  before: 'cb64a64cc461', after: '457dc067cba0', ringing: '55b71f137cfe',
};
const classic = { clock: 'menu 4 2 2', alarm: 'menu 4 1', screen: smallClock };
const navi = { clock: 'menu 8 2 2', alarm: 'menu 8 1', exit: 'c c',
               screen: { ...smallClock, ringing: 'a2d1e4ec8896' } };
const timeSettings = { ...classic, clock: 'menu 4 2 1 2' };
// AM/PM occupies four columns to the right of the digits.
const amPm = menu => ({ ...menu, amPm: true, screen: { ...menu.screen, x: 47 } });
// Bit 0 is the ready indication. Only a physical PWRONX start sets
// bit 1. On keypad-only boards the switch does not appear in 0Eh.
const ready = 0x01, pwronx = 0x02, rtcAlarm = 0x80;
const naviClock = (shortcut, power = 0) => ({
  ...navi, clock: 'menu ' + shortcut + ' 2 2', alarm: 'menu ' + shortcut + ' 1',
  exitClock: 'c c c', power, parked: 60,
});
const phoneClock = naviClock('1 1');
const acceptDate = ' menu@136';
// These editors start with a blank date. Enter 01.01.2002 and select
// Alarm once after entering the time. The two fonts draw different keys.
const datedClock = (clock, alarm, ringing, power) => ({
  clock, alarm, power, parked: 60, confirmAlarm: ' menu',
  date: ' 0@24 1@24 0@24 1@24 2@24 0@24 0@24 2@24' + acceptDate,
  screen: { ...wideClock, height: 65, y: 0, ringing },
});
const menus = {
  '2100': datedClock('menu 4 4 1 2', 'menu 5', 'f48711d08f25', pwronx),
  '3210': naviClock('8', ready | pwronx),
  '3310': phoneClock, '3315': phoneClock, '3330': phoneClock,
  '3350': datedClock('menu 9 2 2', 'menu 9 1', '0079f368fbc9', 0),
  '3395': { ...amPm(naviClock('5')), confirmAlarm: ' menu' },
  '3410': datedClock('menu 4 2 1 2', 'menu 9 1', 'f48711d08f25', 0),
  '3610': datedClock('menu 9 2 2', 'menu 9 1', '0079f368fbc9', pwronx),
  '5510': { ...naviClock('1 2', pwronx), initial: 960, standby: 910, acks: [0x90, 0x20] },
  '5110': navi, '5110i': navi, '5130': navi, '5190': amPm(navi),
  '5210': timeSettings,
  '6190': amPm({ ...classic, clock: 'menu 4 3 3 2', alarm: 'menu 4 3 4' }),
  '8210': classic, '8250': classic, '8290': amPm(classic), '8810': classic,
  '8850': classic, '8890': amPm(classic),
  '8855': { ...timeSettings, saver: 'c14e99fe91f5' },
  '6110': classic, '6130': classic, '6150': classic,
  '6210': { clock: 'menu 4 2 2', alarm: 'menu 4 1', date: acceptDate, screen: wideClock },
  '6250': { clock: 'menu 1 0 3 2', alarm: 'menu 1 0 2', date: acceptDate, screen: wideClock },
  '7110': { clock: 'menu 4 1 2 2', alarm: 'menu 4 1 1', date: acceptDate,
            screen: { ...wideClock, height: 65, y: 0, ringing: '1addd419c61d' } },
};

// Leave time for the standby display to appear before 07:45. Longer
// menu paths and the MU4 startup on 5510 need the shorter off interval.
function menuFor(model) {
  assert.ok(Object.hasOwn(menus, model), 'no clock shortcut recorded for ' + model);
  return { initial: 810, parked: 65, standby: 820, power: ready | pwronx, ...menus[model] };
}

export function clockPlan(model, scenario) {
  const {
    clock, alarm, amPm, saver, date = '', exit = 'end', exitClock = exit,
    confirmAlarm = amPm ? ' menu up' : '', initial, parked, standby,
  } = menuFor(model);
  // The 12-hour clocks default to AM. Their alarm editors default to PM
  // except on the 3395, which offers AM first.
  const set = clock + ' wait@162 0 7 4 3' + (amPm ? ' menu' : '') +
              ' menu@150' + date + ' ' + exitClock + ' wait@110';
  const arm = alarm + ' wait@162 0 7 4 4' + confirmAlarm + ' menu@160 ' + exit + ' wait@95';
  // The 8855 replaces the standby digits with an analogue clock
  // during the last part of the same 820-frame interval.
  const observe = saver ? 'wait@708 wait@112' : 'wait@' + standby;
  // On NPM-5, shifting the entire menu later makes the alarm occur
  // during firmware shutdown, before CCONT removes the supply.
  const overlap = scenario === 'shutdown-alarm';
  if (overlap) assert.equal(model, '5510', 'shutdown-alarm fixture');
  const keys = scenario === 'alarm' || overlap
    ? set + ' ' + arm + ' pwr@190 wait@490 wait@1080 wait@104'
    : set + ' pwr@190 wait@490 wait@' + parked * 60 + ' pwr@100 ' + observe;
  return { initial: overlap ? 1460 : initial, keys: keys.split(' ') };
}

const clock = 7 * 3600 + 43 * 60;
const cause = ready | pwronx | rtcAlarm;

function pixels(pgm, { width, height }) {
  const header = 'P5\n' + width + ' ' + height + '\n255\n';
  assert.equal(pgm.length, header.length + width * height, 'alarm test LCD size');
  assert.equal(pgm.subarray(0, header.length).toString(), header);
  return pgm.subarray(header.length);
}

// Both runners must reach the alarm through the same CCONT inputs.
// Compare the firmware acknowledgement before checking the softkeys.
export function checkAlarm(model, start, wake, pgm) {
  const { screen, power, acks = [0xa0] } = menuFor(model);
  assert.equal(start.clock, clock + 60, 'alarm at 07:44:00');
  assert.equal(start.lines & cause, rtcAlarm | (power & ready), 'alarm with Power released');
  assert.equal(start.lines & 0x30, 0x30, 'second and minute latched at wake');
  // On NPM-5 the alarm is cleared with the second, then the minute
  // is acknowledged separately. Ignore writes for the second alone.
  // An SDL stop may extend past 07:45. Do not mistake that later
  // minute for a second acknowledgement of the alarm at 07:44.
  const clears = [];
  for (const [line, value] of wake.matchAll(/ACK reg0E &= ~([0-9A-F]{2}) .*/g)) {
    const bits = parseInt(value, 16) & ~ready;
    if (bits === 0x20 && Number(line.match(/mono=(\d+)/)?.[1]) >= 60 * 13000000) continue;
    if (bits & 0xa0) clears.push(bits);
  }
  assert.deepEqual(clears, acks, 'alarm and minute after wake');
  checkAlarmDisplay(screen, pgm);
}

function checkAlarmDisplay(screen, pgm) {
  const strip = pixels(pgm, screen).subarray(-screen.width * 8);
  assert.equal(softkeyDigest(strip), screen.ringing, 'alarm softkeys');
}

// With the supply still up, NPM-5 handles the minute and alarm together,
// then requests one software restart. No runner may synthesize a wake.
export function checkShutdownAlarm(log, release, pgm) {
  assert.doesNotMatch(log, /WR  reg05 = 00|RTC_WAKE:|\[rtc-start\]|=== GUI: warm reboot/);
  assert.deepEqual(Array.from(log.matchAll(/\[reset\] CATCH reason=(\d+) /g), m => +m[1]), [14]);
  const alarms = [...log.matchAll(/ACK reg0E &= ~([89A-F][0-9A-F])/g)];
  assert.deepEqual(alarms.map(m => m[1]), ['A0'], 'one combined alarm and minute acknowledgement');
  const keyUp = log.indexOf(release);
  assert.ok(keyUp >= 0 && keyUp < alarms[0].index, 'release Power before the alarm');
  checkAlarmDisplay(menuFor('5510').screen, pgm);
}

export function checkClock(model, scenario, dir, keys, frames, starts, log) {
  const { screen, power, saver, parked, standby } = menuFor(model);
  const { width, x, y, digits, before, after } = screen;
  const index = key => 1 + keys.indexOf(key);
  const frame = key => frames[index(key)];
  const lcd = key => {
    const file = String(index(key)).padStart(2, '0') + '_' + key + '.pgm';
    return readFileSync(join(dir, file));
  };
  const displayed = key => {
    const framePixels = pixels(lcd(key), screen);
    const hash = createHash('sha256');
    for (let i = 0; i < 7; ++i) {
      const left = width * (i + y) + x;
      hash.update(framePixels.subarray(left, left + digits));
    }
    return hash.digest('hex').slice(0, 12);
  };
  assert.equal(displayed('wait@110'), before, '07:43 after setting the clock');
  const cut = frame('wait@490');
  const edges = Array.from(log.matchAll(/^\[rtc-key\] (\d+)$/gm), m => +m[1]);
  assert.deepEqual(edges, scenario === 'clock' ? [1, 0, 1, 0] : [1, 0], 'power key press and release');
  const last = frames.at(-1);
  if (scenario === 'shutdown-alarm') {
    assert.ok(frames.every(f => !f.off) && !starts.length, 'supply must stay on');
    assert.ok(frame('pwr@190').clock < clock + 60 && cut.clock >= clock + 60);
    assert.ok(cut.step < frame('pwr@190').step, 'restart across 07:44');
    assert.ok(last.clock >= clock + 80 && last.clock < clock + 120, 'observe past controller startup');
    checkShutdownAlarm(log, '[rtc-key] 0', lcd('wait@104'));
    assert.ok(last.audio + frame('wait@1080').audio > 0, 'no alarm audio');
    console.log('PASS', model, scenario, '07:44, one firmware restart with supply on');
    return;
  }
  assert.equal(last.off, 0);
  assert.equal(cut.off, 1, 'firmware did not switch off');
  assert.ok(cut.clock >= clock && cut.clock < clock + 60, 'off during 07:43');
  assert.equal(starts.length, 1, 'one power-up');
  assert.equal(starts[0].step, 0);
  if (scenario === 'clock') {
    const held = frame('wait@' + parked * 60);
    assert.deepEqual([held.off, held.step, held.clock], [1, cut.step, cut.clock + parked]);
    assert.equal(starts[0].clock, held.clock);
    assert.equal(starts[0].lines & cause, power, 'CCONT status on Power');
    assert.equal(displayed(saver ? 'wait@708' : 'wait@' + standby), after, '07:44 in standby after restart');
    if (saver) {
      const face = createHash('sha256').update(pixels(lcd('wait@112'), screen)).digest('hex').slice(0, 12);
      assert.equal(face, saver, '07:44 on the analogue clock');
    }
  } else {
    checkAlarm(model, starts[0], log.split('[rtc-start]').at(-1), lcd('wait@104'));
    assert.ok(last.audio + frame('wait@1080').audio > 0, 'no alarm audio');
  }
  console.log('PASS', model, scenario, '07:43 -> 07:44, cut', cut.clock, 'restart', starts[0]);
}
