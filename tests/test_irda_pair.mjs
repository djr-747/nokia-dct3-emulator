// Connect two stock handsets. Run through tools/safe_run.sh, e.g.
// node tests/test_irda_pair.mjs build/rtc-web 6110 8810
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { createHash } from 'node:crypto';
import { mkdirSync, mkdtempSync, readFileSync, readSync, rmSync, writeFileSync, writeSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import Port from '../web/irda-port.js';
import Irda from '../web/irda-peer.js';
import { image } from './irda_handsets.mjs';

// Each process advances to the same guest cycle before it samples the
// optical link. Include empty samples so neither side can run ahead.
export function attach(m) {
  const wrap = m.cwrap.bind(m), decoder = new Irda.Decoder();
  const buf = Buffer.alloc(32768), fd = 3;
  let port, lastRate;

  function read(n) {
    assert.ok(n <= buf.length);
    for (let i = 0; i < n;) {
      const got = readSync(fd, buf, i, n - i);
      assert.ok(got, 'other handset stopped');
      i += got;
    }
  }

  function tick() {
    port ??= Port.open(m);
    const data = port.read();
    if (data.length) decoder.feed(data, frame => {
      if (Buffer.from(frame).includes('BEGIN:VCARD\r\nN:ATA\r\nTEL:55501003\r\nEND:VCARD\r\n'))
        console.log('[pair] transmitted contact');
    });
    // A handset changes rate just after clocking the last byte of UA.
    buf.writeUInt32LE(lastRate || port.baud);
    buf.writeUInt32LE(data.length, 4);
    lastRate = port.baud;
    buf.set(data, 8);
    for (let i = 0; i < 8 + data.length;) i += writeSync(fd, buf, i, 8 + data.length - i);
    read(8);
    const speed = buf.readUInt32LE(), count = buf.readUInt32LE(4);
    if (count) {
      read(count);
      if (speed === port.baud) assert.ok(port.write(buf.subarray(0, count)), 'receiver busy');
    }
  }

  m.cwrap = (name, ...args) => {
    const run = wrap(name, ...args);
    if (name !== 'dct3_web_run_cycles') return run;
    return cycles => {
      for (let i = 1; i <= 6; i++) {
        run(Math.floor(cycles * i / 6) - Math.floor(cycles * (i - 1) / 6));
        tick();
      }
    };
  };
  return m;
}

async function pair(build, sender, receiver) {
  assert.ok(['6110', '6130', '6150'].includes(sender));
  assert.ok(['7110', '8810'].includes(receiver));
  // Enter a new contact, save it, open the phone book and send via IR.
  const send = '5 5 5 0 1 0 0 3 menu 2 8 2 menu wait@116 end down menu menu down down down down menu wait@450';
  const per = 42;
  const frames = send.split(' ').reduce((n, k) => n + (k.startsWith('wait@') ? Number(k.slice(5)) : per), 0);
  const wait = 'wait@' + (frames - 2 * per);
  const dir = mkdtempSync(join(resolve(process.env.TMPDIR || 'tmp'), 'irda-pair-'));
  const children = [];
  function start(model, keys) {
    const { firmware, eeprom } = image(model);
    const out = join(dir, model), log = join(out, 'nav.log');
    mkdirSync(out);
    const proc = spawn('tools/cap.sh', ['-m', '8', log, '--', process.execPath, 'tools/nav.mjs',
      firmware, '--model', model, '--eeprom', eeprom, '--web-build', dir, '--sim', '1',
      '--out', out, '--settle', '780', '--per', String(per), '--', ...keys.split(' ')],
      { env: { ...process.env, TMPDIR: out, SIM_OUT: join(out, 'sim') },
        stdio: ['ignore', 'ignore', 'inherit', 'pipe'], timeout: 300000 });
    const done = once(proc, 'exit');
    children.push({ proc, done, log });
    return proc.stdio[3];
  }
  try {
    writeFileSync(join(dir, 'dct3.js'), [
      'const base = ' + JSON.stringify(resolve(build)) + ';',
      'module.exports = async opts => {',
      '  const m = await require(base + "/dct3.js")({ ...opts, locateFile: n => base + "/" + n });',
      '  return (await import(' + JSON.stringify(import.meta.url) + ')).attach(m);',
      '};'
    ].join('\n'));
    const a = start(sender, send), b = start(receiver, 'menu 9 ' + wait);
    a.pipe(b);
    b.pipe(a);
    await Promise.all(children.map(async ({ done, log }) => {
      const [status] = await done, output = readFileSync(log, 'utf8');
      assert.equal(status, 0, output.slice(-1200));
      assert.doesNotMatch(output, /RESET-SUMMARY|unmodeled/i);
    }));
    assert.match(readFileSync(children[0].log, 'utf8'), /^\[pair\] transmitted contact$/m);
    // The text "Business card received" stays still while the indicators blink.
    const [w, h, expected] = receiver === '7110' ? [96, 65, '7bf53dd12201dc1f'] : [84, 48, '9f168e46c5cfc143'];
    const pgm = readFileSync(join(dir, receiver, '03_' + wait + '.pgm'));
    const header = 'P5\n' + w + ' ' + h + '\n255\n';
    assert.equal(pgm.subarray(0, header.length).toString(), header);
    const area = pgm.subarray(header.length + w * 8, header.length + w * (h - 9));
    assert.equal(createHash('sha256').update(area).digest('hex').slice(0, 16), expected, 'receiver LCD');
    console.log('PASS', sender, 'to', receiver, 'contact on wire and receipt on handset');
  } finally {
    for (const { proc } of children) if (proc.exitCode === null) proc.kill();
    await Promise.allSettled(children.map(c => c.done));
    rmSync(dir, { recursive: true, force: true });
  }
}

if (process.argv[1] === fileURLToPath(import.meta.url)) await pair(...process.argv.slice(2));
