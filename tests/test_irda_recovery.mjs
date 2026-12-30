// Run nav's stock handset while a separate peer disappears after IAS connect.
// Interpose only on the host batch boundary. All traffic uses the public port.
import assert from 'node:assert/strict';
import { readFileSync, writeFileSync } from 'node:fs';
import { join, resolve } from 'node:path';
import Port from '../web/irda-port.js';
import Irda from '../web/irda-peer.js';

export function recoveryBuild(dir, build, input) {
  writeFileSync(join(dir, 'dct3.js'), `
const base = ${JSON.stringify(resolve(build))};
module.exports = async opts => {
  const m = await require(base + '/dct3.js')({ ...opts, locateFile: n => base + '/' + n });
  const { attach } = await import(${JSON.stringify(import.meta.url)});
  return attach(m, ${JSON.stringify(input)});
};
`);
  return dir;
}

export function attach(m, input) {
  const card = readFileSync(input);
  const rates = [];
  let port, lost, fallback, off, accepted, complete;
  let peer = new Irda.Peer();
  peer.send(card);

  // Spoil the FCS of the first XID. The next transmission must be a
  // retry, with no reply (even a partial reply) from the handset.
  const noisy = {
    get baud() { return port.baud; },
    read() {
      const bytes = port.read();
      if (peer.sent === 1) assert.equal(bytes.length, 0, 'handset answered bad XID');
      return bytes;
    },
    write(bytes) {
      if (peer.sent < 2) assert.equal(peer.phase, 'discover');
      if (!peer.sent) bytes[bytes.length - 2] ^= 1;
      return port.write(bytes);
    }
  };

  function tick(now) {
    // Leave the peer disconnected for the first second of the timeout.
    if (lost !== undefined && now - lost < 1000) return;
    port ??= Port.open(m);
    const rate = port.baud;
    if (rates.at(-1) !== rate) {
      rates.push(rate);
      console.log('[recovery] baud', rate, 'at', Math.round(now));
    }
    if (lost === undefined) {
      peer.pump(noisy, now);
      // The IAS reply proves the handset received the connect request.
      // Drop the endpoint before the peer issues its service query.
      if (peer.phase === 'ias-query') {
        assert.equal(rate, 115200);
        assert.equal(peer.decoder.rejected, 0);
        port.close();
        port = peer = null;
        lost = now;
        console.log('[recovery] detached at', Math.round(now));
      }
    } else if (!peer) {
      port.read(); // Passive observer. No acknowledgements or retries.
      if (fallback === undefined && rate === 9600) fallback = now;
      if (off === undefined && rate === 0) off = now;
      if (off !== undefined && rate === 9600) {
        assert.deepEqual(rates, [0, 9600, 115200, 9600, 0, 9600]);
        assert.ok(fallback - lost >= 1000 && fallback - lost < 10000);
        assert.ok(off - fallback >= 100000 && off - fallback < 125000);
        peer = new Irda.Peer({ notify(event) {
          if (event.type === 'accepted') accepted = event.bytes;
          if (event.type === 'complete') complete = true;
        }});
        peer.send(card);
      }
    } else {
      peer.pump(port, now);
      if (complete) {
        assert.equal(accepted, card.length);
        assert.equal(peer.rate, 115200);
        assert.equal(peer.decoder.rejected, 0);
        port.close();
        console.log('[recovery] received', accepted, 'bytes after loss',
          Math.round(fallback - lost), 'ms and idle', Math.round(off - fallback), 'ms');
      }
    }
  }

  const wrap = m.cwrap;
  m.cwrap = (name, ...args) => {
    const run = wrap(name, ...args);
    if (name !== 'dct3_web_run_cycles') return run;
    return cycles => {
      run(cycles);
      if (!complete) tick(m._dct3_web_cycles() / 13000);
    };
  };
  return m;
}
