// Optical traffic is paced by guest time, independent of the host's speed.
import { resolve } from 'node:path';
import Port from '../web/irda-port.js';
import { contactTransfer } from './irda-files.mjs';

export function createIrdaReplay() {
  const options = {};
  let port, transfer;
  return {
    option(name, value) {
      if (!['--irda-send', '--irda-receive', '--irda-rate'].includes(name)) return false;
      if (!value || value.startsWith('--')) throw Error('Missing value for ' + name);
      const key = name.slice('--irda-'.length);
      if (key in options) throw Error('Duplicate ' + name);
      options[key] = key === 'rate' ? Number(value) : resolve(value);
      return true;
    },
    attach(M, C) {
      if (!Object.keys(options).length) return;
      transfer = contactTransfer(options);
      port = Port.open(M);
      const run = C.runCyc;
      C.runCyc = cycles => {
        run(cycles);
        transfer.peer.pump(port, C.cycles() / 13000);
      };
    },
    finish() {
      if (!port) return;
      port.close();
      transfer.finish();
    }
  };
}
