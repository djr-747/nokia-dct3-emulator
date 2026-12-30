#!/usr/bin/env node
// Local PC side of an emulated infrared transceiver. The native runner
// sets the raw serial mode. No access to the handset's storage is needed.
import { closeSync, constants, openSync, readSync, writeSync } from 'node:fs';
import { isatty } from 'node:tty';
import { performance } from 'node:perf_hooks';
import { setTimeout as delay } from 'node:timers/promises';
import { parseArgs } from 'node:util';
import { contactTransfer } from './irda-files.mjs';

const usage = `Usage: node tools/irda.mjs PTY [--send FILE.vcf] [--receive NEWFILE.vcf]
                          [--rate BIT/S] [--timeout SECONDS]
Start ./run 8210 gui IRDAPTY=1 and use the path printed by [irda] peer=.
Activate reception on the handset with Menu 9, Menu 8 on the 5210 and
8855, or Menu 1 then 2 on the 6250. To receive a card here, choose
Send via IR on a saved contact. Both options can be used in one session.
The default maximum rate is 115200 bit/s. The default timeout is 120 s.`;

function tryIO(operation, fd, bytes) {
  try {
    return operation(fd, bytes, 0, bytes.length, null);
  } catch (error) {
    if (['EAGAIN', 'EWOULDBLOCK', 'EINTR'].includes(error.code)) return 0;
    throw error;
  }
}

function serialPeer(fd) {
  const input = new Uint8Array(2048);
  let output = null;
  function flush() {
    if (!output) return;
    const n = tryIO(writeSync, fd, output);
    output = n === output.length ? null : output.subarray(n);
  }
  return {
    read() {
      flush();
      return input.subarray(0, tryIO(readSync, fd, input));
    },
    write(bytes) {
      if (output) return false;
      output = bytes;
      flush();
      return true;
    }
  };
}

async function main() {
  const { values, positionals } = parseArgs({ allowPositionals: true, options: {
    help: { type: 'boolean', short: 'h' },
    send: { type: 'string' }, receive: { type: 'string' },
    rate: { type: 'string', default: '115200' },
    timeout: { type: 'string', default: '120' }
  }});
  if (values.help) return console.log(usage);
  if (positionals.length !== 1 || (!values.send && !values.receive)) throw Error(usage);
  const seconds = Number(values.timeout);
  if (!Number.isFinite(seconds) || seconds <= 0 || seconds > 3600)
    throw Error('Use a timeout between 0 and 3600 seconds');
  const transfer = contactTransfer({ ...values, rate: Number(values.rate),
    attempts: Math.ceil(seconds / 2) + 1 });
  const fd = openSync(positionals[0], constants.O_RDWR | constants.O_NOCTTY | constants.O_NONBLOCK);
  try {
    if (!isatty(fd)) throw Error('Expected the terminal printed by IRDAPTY=1');
    const port = serialPeer(fd);
    const deadline = performance.now() + seconds * 1000;
    if (values.send) console.log('[irda] waiting for infrared reception on the handset');
    if (values.receive) console.log('[irda] listening for a contact from the handset');
    while (!transfer.done && performance.now() < deadline) {
      transfer.peer.pump(port, performance.now());
      if (!transfer.done) await delay(4);
    }
    transfer.finish();
  } finally {
    closeSync(fd);
  }
}

main().catch(error => {
  console.error('[irda] ' + error.message);
  process.exitCode = 1;
});
