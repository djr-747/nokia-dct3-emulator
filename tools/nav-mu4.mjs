// Install optional 5510 board images before boot and replay physical plug events.
import { readFileSync, statSync } from 'node:fs';
import { basename, resolve } from 'node:path';
import '../web/mu4.js';

export function createMu4Replay() {
  const files = new Map();
  const tracks = [];
  let frames = 0, left = 0, right = 0;
  const active = () => files.has('--mu4');
  const optionalImage = option => files.has(option) ? readFileSync(files.get(option)) : null;

  return {
    option(name, value) {
      if (!['--mu4', '--mu4-msp430', '--mu4-maskrom', '--mu4-track', '--mu4-line-wav'].includes(name)) return false;
      if (!value || value.startsWith('--')) throw Error('Missing path for ' + name);
      if (name === '--mu4-track') tracks.push(resolve(value));
      else files.set(name, resolve(value));
      return true;
    },

    async install(M) {
      if (!active()) {
        if (files.size || tracks.length) throw Error('Music board inputs require --mu4 DIR');
        return;
      }
      const dir = files.get('--mu4');
      const controller = optionalImage('--mu4-msp430');
      const revision = await globalThis.DCT3Mu4.install(M,
        readFileSync(resolve(dir, 'ResidentBoot.bin')),
        readFileSync(resolve(dir, 'FactoryNAND.pages.bin')),
        controller, optionalImage('--mu4-maskrom'));
      console.log('5510 verified ' + revision + (controller ? ' MSP430' : ' HLE'));
      if (tracks.length) {
        const library = [];
        for (const path of tracks) {
          const file = Object.assign(new Blob([readFileSync(path)]), {name: basename(path)});
          library.push(await globalThis.DCT3Mu4.readTrack(file));
        }
        await globalThis.DCT3Mu4.setTracks(M, library);
      }
    },

    async checkAttached(M) {
      if (active() && !M._dct3_web_mu4_attached())
        throw Error('The 5510 music board did not attach');
      const wav = files.get('--mu4-line-wav');
      if (wav) {
        await globalThis.DCT3Mu4.setLineSource(M, {
          size: statSync(wav).size,
          arrayBuffer: () => readFileSync(wav)
        });
      }
    },

    // Drain the same jack stream as the interactive browser. No file capture.
    listen(M) {
      if (!active()) return;
      const n = M._dct3_web_mu4_pcm_read();
      if (!n) return;
      const start = M._dct3_web_mu4_pcm_ptr() >>> 1;
      for (let i = start; i < start + 2 * n; i += 2) {
        left = Math.max(left, Math.abs(M.HEAP16[i]));
        right = Math.max(right, Math.abs(M.HEAP16[i + 1]));
      }
      frames += n;
    },

    jack(M, action, step, label, frames) {
      const jack = /^jack:(mono|stereo|line)=(on|off)$/.exec(action);
      if (!jack || !active() || !M._dct3_web_mu4_jacks)
        throw Error('Invalid or unavailable jack action ' + action);
      const [mask, set] = {
        mono: [1, M._dct3_web_set_headset],
        stereo: [2, M._dct3_web_mu4_stereo],
        line: [4, M._dct3_web_mu4_line_in]
      }[jack[1]];
      const before = M._dct3_web_mu4_jacks();
      const on = jack[2] === 'on';
      step(label.replace(':', '_'), () => set(Number(on)), frames);
      const after = M._dct3_web_mu4_jacks();
      if (before < 0 || after !== (on ? before | mask : before & ~mask))
        throw Error('Wrong jack states after ' + action);
      console.log('[MU4] ' + action + ' mask=' + after);
    },

    report(M) {
      if (!active() || !M._dct3_web_mu4_status) return;
      const state = JSON.parse(M.cwrap('dct3_web_mu4_status', 'string', [])());
      console.log('[MU4] ' + JSON.stringify({ ...state, frames, left, right }));
      if (!state || state.firmware !== Number(files.has('--mu4-msp430')) ||
          state.failed || state.overruns || state.resets)
        throw Error('MU4 controller error, reset, overrun or missing board');
    }
  };
}
