// Files at the local peer. The handset never selects an output path.
import { existsSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import Irda from '../web/irda-peer.js';

export function contactTransfer({ send, receive, rate, attempts }, log = console.log) {
  if (!send && !receive) throw Error('Choose a vCard to send or a new file to receive');
  if (receive && existsSync(receive)) throw Error('The destination already exists');
  let sent = false, saved = false;
  const peer = new Irda.Peer({ rate, attempts, notify(event) {
    switch (event.type) {
    case 'discovered': log('[irda] discovered ' + event.name); break;
    case 'connected': log('[irda] negotiated ' + event.rate + ' bit/s'); break;
    case 'service': log('[irda] ' + (event.name || 'OBEX') + ' selector ' + event.selector); break;
    case 'acknowledged': log('[irda] phone acknowledged ' + event.bytes + ' bytes'); break;
    case 'accepted': log('[irda] phone accepted ' + event.bytes + ' bytes'); break;
    case 'complete': sent = true; break;
    case 'card':
      if (!receive || saved) break;
      writeFileSync(receive, event.bytes, { flag: 'wx', mode: 0o600 });
      saved = true;
      log('[irda] received ' + event.bytes.length + ' bytes');
      break;
    }
  }});
  if (send) {
    const input = statSync(send);
    if (!input.isFile() || input.size > Irda.MAX_CARD) throw Error('Expected a vCard up to 4 KiB');
    peer.send(readFileSync(send));
  }
  return {
    peer,
    get done() { return (!send || sent) && (!receive || saved); },
    finish() {
      log('[irda] frames sent=' + peer.sent + ' received=' + peer.received +
          ' rejected=' + peer.decoder.rejected);
      if (send && !sent) throw Error('Incomplete vCard transfer during ' + peer.phase);
      if (receive && !saved) throw Error('No complete vCard received');
    }
  };
}
