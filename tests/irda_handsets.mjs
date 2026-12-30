// Pinned stock images with a fresh factory partition. Menu digits and
// phone book actions belong to the firmware, never to the transceiver.
import assert from 'node:assert/strict';
import { readFileSync, writeFileSync } from 'node:fs';
import { join, resolve } from 'node:path';

const images = {
  5210: ['NSM-5', '5.40 A (EEPROM)', '8'],
  6110: ['NSE-3', '5.48 A', '9'],
  6130: ['NSK-3', '5.61 A', '9'],
  6150: ['NSM-1', '5.23 A', '9'],
  6210: ['NPE-3', '5.56 A', '9'],
  6250: ['NHM-3', '5.00 A', '1 2'],
  7110: ['NSE-5', '5.01 A', '9'],
  8210: ['NSM-3', '5.31 A', '9'],
  8250: ['NSM-3D', '6.02 J', '9'],
  8290: ['NSB-7', '5.22 A', '9'],
  8810: ['NSE-6', '6.02 A', '9'],
  8850: ['NSM-2', '5.31 A (EEPROM)', '9'],
  8855: ['NSM-4', '5.13 P (EEPROM)', '8'],
  8890: ['NSB-6', '12.16 A', '9']
};

export function image(model) {
  assert.ok(Object.hasOwn(images, model), 'Unknown infrared replay model ' + model);
  const [type, release, digits] = images[model];
  const root = 'firmware/' + model + '/' + type;
  const version = release.split(' ')[0];
  const firmware = root + '/v' + version + '/Nokia ' + model + ' ' + type + ' v' + release + '.fls';
  const eeprom = root + '/nvram/factory-default.bin';
  return { firmware, eeprom, digits };
}

export function handset(model, card, { rom5, firmware: input } = {}) {
  const { firmware, eeprom, digits } = image(model);
  const settle = model === '8210' && !rom5 ? 560 : 840;
  if (model === '8890' && rom5 && input) {
    const header = readFileSync(input).toString('latin1', 0x1fc, 0x214);
    if (/^V 12\.15\n[^\n]+\nNSB-6\n/.test(header)) {
      // Start before the second band search. The fifth Down selects
      // Print via IR on this release. Send via IR is one row earlier.
      const keys = 'menu 9 wait@190 menu down menu menu menu wait@162 ' +
                   'menu menu down down down down menu wait@90 wait@215 wait@156';
      return { firmware: input, eeprom, settle: 315, cell: '1:-84', keys,
               confirmation: '18_wait@215.pgm', returned: card };
    }
  }
  if (['6110', '6130', '6150', '8810'].includes(model)) {
    const saveKeys = 'menu ' + digits + ' wait@215 menu down menu menu menu wait@160 menu';
    const keys = saveKeys + ' menu down down down down menu wait@490';
    const early = model !== '8810';
    return { firmware, eeprom, settle, saveKeys, keys, name: early ? '6100' : '8810',
             phonet: early ? 4 : 6, returned: early ? card.replace('VERSION:2.1\r\n', '') : card };
  }
  const receive = 'menu ' + digits + (model === '7110' ? ' wait@212' : ' wait@172');
  if (model === '7110') {
    const save = 'menu down menu menu wait@178 end wait@80';
    const memory = 'names ' + 'down '.repeat(6) + 'menu menu down menu wait@125 end wait@86';
    const send = 'names menu menu ' + 'down '.repeat(10) + 'menu wait@490';
    return { firmware, eeprom, settle, keys: [receive, save, memory, send].join(' '),
             returned: card.replace('TEL:', 'TEL;PREF:') };
  }
  if (model === '6210' || model === '6250') {
    // Save writes to the phone. Select that memory before opening Names.
    const save = 'menu down menu menu wait@162';
    const memory = 'names down down down down down menu menu down menu wait@135 end wait@64';
    const send = 'down menu menu ' + 'down '.repeat(8) + 'menu wait@480';
    return { firmware, eeprom, settle, keys: [receive, save, memory, send].join(' '),
             returned: card.replace('TEL:', 'TEL;PREF:') };
  }
  const save = 'menu down menu menu menu wait@162';
  // The North American 8290 includes an extra e-mail entry in Options.
  const down = 'down '.repeat(model === '8290' ? 6 : 5);
  const send = 'menu menu ' + down + 'menu wait@90 wait@180';
  const extra = model === '8210' ? '' : ' wait@180';
  const keys = [receive, save, send].join(' ') + extra;
  const utf8 = ['5210', '8250', '8855'].includes(model);
  const returned = utf8 ? card.replace('N:Ava', 'N;CHARSET=UTF-8:Ava') : card;
  return { firmware, eeprom, settle, keys, returned };
}

// Check the same discovery, service and transfer events on both hosts.
export function checkTransfer(log, model, phone, rate, bytes) {
  const discovered = /^\[irda\] discovered (.+)$/m.exec(log);
  assert.equal(discovered?.[1].replace(/ +/g, ' '), 'Nokia ' + (phone.name || model), model + ' discovery');
  assert.ok(log.includes('[irda] negotiated ' + rate + ' bit/s'));
  if (phone.phonet) {
    assert.ok(log.includes('[irda] PhoNet selector ' + phone.phonet + '\n'));
    assert.ok(log.includes('[irda] phone acknowledged ' + phone.returned.length + ' bytes'));
  } else {
    assert.match(log, /\[irda\] OBEX selector 2\b/);
    assert.ok(log.includes('[irda] phone accepted ' + bytes + ' bytes'));
  }
  const frames = /\[irda\] frames sent=(\d+) received=(\d+) rejected=(\d+)/.exec(log);
  assert.ok(frames && Number(frames[3]) === 0);
  return frames;
}

// C54x accepts a separate program and data ROM. Keep both out of the
// default WebAssembly build, just as for a user-supplied handset image.
export function installRom5(m) {
  const set = m.cwrap('dct3_web_setenv', null, ['string', 'string']);
  for (const [name, file] of [['DSP54_IMAGE', 'program.be16'], ['DSP54_DROM', 'drom.txt']]) {
    const source = new URL('../firmware/dsp/rom5/' + file, import.meta.url);
    m.FS.writeFile('/' + file, readFileSync(source));
    set(name, '/' + file);
  }
  return m;
}

export function rom5Build(dir, build) {
  writeFileSync(join(dir, 'dct3.js'), [
    'const base = ' + JSON.stringify(resolve(build)) + ';',
    'module.exports = async opts => {',
    '  const m = await require(base + "/dct3.js")({ ...opts, locateFile: n => base + "/" + n });',
    '  return (await import(' + JSON.stringify(import.meta.url) + ')).installRom5(m);',
    '};'
  ].join('\n'));
  return dir;
}
