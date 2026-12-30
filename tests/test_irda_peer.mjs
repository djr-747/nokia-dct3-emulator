// Firmware-free SIR, IrLAP, IAS, OBEX and PhoNet checks.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { join, resolve } from 'node:path';
import Irda from '../web/irda-peer.js';
import { contactTransfer } from '../tools/irda-files.mjs';

const bytes = hex => Uint8Array.from(Buffer.from(hex.replace(/ /g, ''), 'hex'));
const card = Buffer.from('BEGIN:VCARD\r\nVERSION:2.1\r\nN:Ava\r\nTEL:5550100\r\nEND:VCARD\r\n');
const quoted = bytes('ff c0 46 10 7d e0 7d e1 7d 5d e6 87 c1');
const plain = bytes('46 10 c0 c1 7d');
assert.deepEqual(Irda.encode(plain, 1), quoted);
const captured = bytes('ffffffffffffffffffffffc0febf0100003bb445237d5d2a000000b125004e6f6b696120383231301a1ac1');
const decoder = new Irda.Decoder();
let accepted = [];
const feed = b => decoder.feed(b, p => accepted.push(p));
for (const b of captured) feed([b]);
assert.deepEqual(accepted.pop(), bytes('febf0100003bb445237d2a000000b125004e6f6b69612038323130'));
feed(bytes('ff c0 47 11 20 05 c1 c0 7d c1 c0'));
feed(new Uint8Array(5000));
feed(bytes('c0 01 02'));
feed(quoted);
assert.deepEqual(accepted, [plain]);
assert.equal(decoder.rejected, 3);
assert.throws(() => Irda.contact(new Uint8Array(4100)));
assert.throws(() => Irda.contact(Buffer.from('not a card')));
assert.throws(() => Irda.contact(Buffer.concat([card, card])));
assert.deepEqual(Buffer.from(Irda.contact(Buffer.from(card.toString().replaceAll('\r', '')))), card);
assert.throws(() => new Irda.Peer({ rate: 230400 }));
assert.throws(() => new Irda.Peer({ attempts: 0 }));

function session(peer) {
  let now = 0, incoming;
  const sent = [], decode = new Irda.Decoder();
  const port = {
    baud: 9600,
    read: () => incoming,
    write(data) { decode.feed(data, p => sent.push(p)); return true; }
  };
  return {
    sent, port,
    tick(ms = 20, packet) {
      incoming = packet ? Irda.encode(packet) : [];
      peer.pump(port, now += ms);
    }
  };
}

// A terminal has no power sensor. The phone might only be switched
// to infrared after several discovery attempts.
const serial = new Irda.Peer({ attempts: 4 });
serial.send(card);
const tty = session(serial);
delete tty.port.baud;
tty.tick(0);
for (let i = 1; i <= 4; i++) {
  tty.tick(500);
  assert.equal(tty.sent.length, i);
  if (i < 4) tty.tick(1500);
}
assert.throws(() => tty.tick(1500), /timeout during discover/);

// Responses use a different remote device ID and service number than
// the stock replay. Each must be read from the response on this link.
function negotiate(input = card, info = 1) {
  const events = [];
  const peer = new Irda.Peer({ notify: e => events.push(e), rate: 38400 });
  peer.send(input);
  const { tick, sent, port } = session(peer);
  port.baud = 0;
  tick(6000);
  assert.equal(sent.length, 0);
  port.baud = 9600;
  tick();
  tick(500);
  assert.deepEqual(sent.pop(), bytes('ff3f0145231b2affffffff000000'));
  tick(40, bytes('febf010102030405060708000000b12500426164'));
  assert.deepEqual(events, []);
  tick(40, bytes('febf010102030445231b2a000000b1250054657374'));
  tick(140);
  assert.equal(sent.pop()[12], 255);
  tick(160);
  assert.deepEqual(sent.pop().slice(0, 14), bytes('ff9345231b2a010203044601010e'));
  tick(50, [...bytes('46730102030445231b2a01013e8301'), info]);
  tick();
  assert.deepEqual(sent.pop(), bytes('4711'));
  return { tick, sent, events };
}

// Losing a supervisory poll during the speed change is recoverable.
// Keep the original deadline and do not repeat an IAS request.
{
  const { tick, sent } = negotiate();
  tick(499);
  assert.equal(sent.length, 0);
  tick(1);
  assert.deepEqual(sent.pop(), bytes('4711'), 'repeat the first ready poll');
  tick(30, bytes('4611'));
  tick();
  assert.deepEqual(sent.pop(), bytes('4710804a0100'));
  tick(500, bytes('4611')); // duplicate RR still acknowledges sequence zero
  assert.equal(sent.length, 0);
  assert.throws(() => tick(1000), /timeout during ias-connect/);
}
{
  const { tick, sent } = negotiate();
  tick(500);
  tick(500);
  assert.deepEqual(sent, [bytes('4711'), bytes('4711')]);
  assert.throws(() => tick(500), /timeout during ready/);
}

function discover(input, info) {
  const { tick, sent, events } = negotiate(input, info);
  tick(30, bytes('4611'));
  tick();
  assert.deepEqual(sent.pop(), bytes('4710804a0100'));
  tick(30, bytes('4630ca008100'));
  tick();
  assert.equal(Buffer.from(sent.pop().slice(-19)).toString(), 'IrDA:TinyTP:LsapSel');
  return { tick, sent, events };
}

function link(service) {
  const { tick, sent, events } = discover();
  tick(30, [...bytes('46524a0084000001000301000000'), service]);
  tick();
  assert.deepEqual(sent.pop(), bytes('4754804a0201'));
  tick(30, bytes('4671'));
  tick();
  assert.deepEqual(sent.pop(), Uint8Array.of(0x47, 0x56, service | 0x80, 0x4a, 1, 0, 12));
  assert.deepEqual(events, [{ type: 'discovered', name: 'Test' },
    { type: 'connected', rate: 38400 }, { type: 'service', selector: service }]);
  assert.throws(() => tick(1800), /timeout/);
}
link(19);
assert.throws(() => link(0), /IAS/);

// Only a genuine "class unavailable" reply can select the older
// service. Use a different selector from both measured firmware values.
function phoneLink(input, info, selector = 9) {
  const s = discover(input, info);
  s.tick(30, bytes('46524a008401'));
  s.tick();
  assert.deepEqual(s.sent.pop(), Uint8Array.from([...bytes('4754004a840c'),
    ...Buffer.from('Nokia:PhoNet'), 18, ...Buffer.from('IrDA:IrLMP:LsapSel')]));
  s.tick(30, [...bytes('46744a0084000001000601000000'), selector]);
  s.tick();
  assert.deepEqual(s.sent.pop(), bytes('477689040100'));
  assert.deepEqual(s.events.at(-1), { type: 'service', name: 'PhoNet', selector });
  return s;
}

for (const info of [1, 3]) {
  const { tick, sent, events } = phoneLink(card, info);
  tick(30, bytes('469684098100'));
  tick();
  const expected = info === 1 ? Buffer.from(card.toString().replace('VERSION:2.1\r\n', '')) : card;
  assert.deepEqual(sent.pop(), Uint8Array.from([...bytes('4798090400147f001200'), expected.length + 7,
    ...bytes('0c0c040402e200'), ...expected]));
  tick(30, bytes('4691')); // N(R) still acknowledges the old window.
  tick();
  assert.equal(sent.length, 0);
  tick(30, bytes('46b1'));
  tick();
  assert.deepEqual(sent.pop(), bytes('4753'));
  assert.deepEqual(events.at(-1), { type: 'acknowledged', bytes: expected.length });
  tick(30, bytes('46730102030445231b2a'));
  assert.equal(events.at(-1).type, 'complete');
}
for (const invalid of ['46524a008402', '46524a00840100', '46524b008401'])
  assert.throws(() => discover().tick(30, bytes(invalid)), /IAS/);
assert.throws(() => phoneLink(card, 1, 0), /IAS/);
assert.throws(() => phoneLink(card, 1).tick(30, bytes('469684048100')), /refused/);
const tooLong = Buffer.from(card.toString().replace('Ava', 'Ava Example'));
assert.throws(() => phoneLink(tooLong, 1), /48 bytes/);

// When the phone is primary, do not claim a discovery slot until its
// hints identify the older service. The sender chooses the link address.
const slot = bytes('ff3f010000393effffffff010000');
const hints = bytes('ff3f010000393effffffff01ff0081010054657374');
const connect = bytes('ff930000393e45231b2a1801013e8201078301018401018501fc8601010801ff');
const compact = Buffer.from(card.toString().replace('VERSION:2.1\r\n', ''));
const envelope = [...bytes('1998060400147f001200330c0c040402e200'), ...compact];

// NSK-3 v5.61 A took 2129 ms between sweeps on the native port.
// The entire sweep can exceed the timeout even with no long silence.
function discoverySlot(n) {
  const p = slot.slice();
  p[12] = n;
  return p;
}

for (const interval of [250, 550]) {
  const { tick, sent } = session(new Irda.Peer({ rate: 38400 }));
  tick(0, hints);
  tick(2129, slot);
  assert.equal(sent.pop()[1], 0xbf);
  for (let i = 1; i < 6; i++) tick(interval, discoverySlot(i));
  tick(interval, hints);
  assert.deepEqual(sent, []);
  tick(150, connect);
  assert.equal(sent.pop()?.[1], 0x73, 'active discovery expired during the sweep');
}

// Only another valid slot from the same source extends the session.
const foreign = discoverySlot(1);
foreign[6] ^= 1;
for (const stray of [foreign, discoverySlot(6), [...discoverySlot(1), 0]]) {
  const { tick, sent } = session(new Irda.Peer());
  tick(0, hints);
  tick(700, slot);
  assert.equal(sent.pop()[1], 0xbf);
  tick(2000, stray);
  tick(500, connect);
  assert.deepEqual(sent, []);
}

function incoming() {
  const events = [];
  const peer = new Irda.Peer({ rate: 38400, notify: e => events.push(e) });
  const { tick, sent, port } = session(peer);
  tick(0, slot);
  tick(30, bytes('ff3f010000393effffffff01ff00b1250054657374'));
  tick(500, slot);
  tick(30, hints);
  tick(500, bytes('ff3f010000393fffffffff010000'));
  tick(30, connect); // No XID response to that sender yet.
  tick(3000, slot); // Discovery expired.
  assert.deepEqual(sent, []);
  tick(30, hints);
  tick(700, slot);
  assert.deepEqual(sent.pop().slice(0, 14), bytes('febf0145231b2a0000393e010000'));
  tick(500, hints);
  tick(30, connect);
  assert.deepEqual(sent.pop().slice(0, 13), bytes('187345231b2a0000393e01010e'));
  assert.throws(() => peer.send(card), /in progress/);
  tick(50, bytes('1911'));
  assert.deepEqual(sent.pop(), bytes('1811'));
  for (let i = 0; i < 2; i++) {
    tick(30, bytes('191080030100'));
    assert.deepEqual(sent.pop(), bytes('183083008100'));
  }
  // This service is not installed. The phone then looks up PhoNet.
  tick(30, [...bytes('19320003840f'), ...Buffer.from('Nokia:NBSrouter'), 18, ...Buffer.from('IrDA:IrLMP:LsapSel')]);
  assert.deepEqual(sent.pop(), bytes('185203008401'));
  tick(30, [...bytes('19540003840c'), ...Buffer.from('Nokia:PhoNet'), 18, ...Buffer.from('IrDA:IrLMP:LsapSel')]);
  assert.deepEqual(sent.pop(), bytes('187403008400000100060100000006'));
  tick(30, bytes('197686040100'));
  assert.deepEqual(sent.pop(), bytes('189684068100'));
  return { tick, sent, port, events };
}

{
  const { tick, sent, events } = incoming();
  for (let i = 0; i < 2; i++) {
    tick(30, envelope);
    assert.deepEqual(sent.pop(), bytes('18b1'));
  }
  tick(30, bytes('1953'));
  assert.deepEqual(sent.pop(), bytes('187345231b2a0000393e'));
  assert.deepEqual(events, []);
  tick(60);
  tick(30, bytes('1953'));
  tick(80);
  assert.deepEqual(events, [{ type: 'card', bytes: Uint8Array.from(compact) }]);
}

// Change the link, sequence, LSAPs, length, message or vCard. An
// incomplete link must never release the previous phone's contact.
for (const index of [0, 1, 2, 3, 6, 10, 16, 18]) {
  const { tick, events } = incoming();
  const bad = envelope.slice();
  bad[index] ^= 2;
  tick(30, bad);
  tick(30, bytes('1953'));
  tick(60);
  assert.deepEqual(events, []);
}
for (const loss of ['timeout', 'off']) {
  const { tick, events, port } = incoming();
  tick(30, envelope);
  if (loss === 'off') port.baud = 0;
  tick(loss === 'off' ? 20 : 3000);
  port.baud = 9600;
  tick(30, bytes('1953'));
  tick(60);
  assert.deepEqual(events, []);
}

const body = [0x49, 0, 3 + card.length, ...card];
const packet = [0x82, 0, 3 + body.length, ...body];
const ui = (n, data) => [0xff, 0x13, 0x70, 0x70, 1, 0x10 + n, ...data];
const first = ui(0, packet.slice(0, 24)), last = ui(1, packet.slice(24));
const cards = [];
const listen = session(new Irda.Peer({ notify: e => cards.push(e) }));
listen.tick(0, last);
listen.tick(1, first);
listen.tick(2, ui(2, packet.slice(24)));
listen.tick(3, last);
listen.tick(4, first);
listen.tick(6000, last);
listen.tick(10, first);
listen.port.baud = 0;
listen.tick();
listen.port.baud = 9600;
listen.tick(10, last);
listen.tick(10, ui(0, [0x82, 0, 6, 1, 0, 0]));
assert.deepEqual(cards, []);
listen.tick(10, first);
listen.tick(500, last);
assert.deepEqual(cards, [{ type: 'card', bytes: Uint8Array.from(card) }]);

const home = resolve(process.env.TMPDIR || 'tmp');
mkdirSync(home, { recursive: true });
const dir = mkdtempSync(join(home, 'irda-files-'));
try {
  const receive = join(dir, 'card.vcf');
  const peer = contactTransfer({ receive }, () => {});
  assert.throws(() => peer.finish(), /No complete/);
  writeFileSync(receive, 'keep');
  assert.throws(() => session(peer.peer).tick(0, ui(0, packet)), /EEXIST/);
  assert.throws(() => contactTransfer({ receive }), /already exists/);
  const cli = (...args) => spawnSync(process.execPath, ['tools/irda.mjs', ...args],
    { encoding: 'utf8', timeout: 3000 });
  assert.match(cli('--help').stdout, /IRDAPTY/);
  const path = join(dir, 'new.vcf');
  for (const [options, message] of [
    [['--receive', path], /Expected the terminal/],
    [['--receive', path, '--timeout', 'NaN'], /timeout/],
    [['--receive', path, '--rate', '4000000'], /rate/i],
    [['--receive', receive], /already exists/]
  ]) {
    const run = cli(receive, ...options);
    assert.equal(run.status, 1, run.stderr);
    assert.match(run.stderr, message);
  }
  assert.equal(readFileSync(receive, 'utf8'), 'keep');
} finally {
  rmSync(dir, { recursive: true, force: true });
}
console.log('PASS SIR framing, negotiation, IAS, OBEX, PhoNet, timeout and file handling');
