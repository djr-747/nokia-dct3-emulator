import { writeFileSync } from 'node:fs';
import { join, resolve } from 'node:path';

// Inject this observer into the temporary CommonJS module that nav loads.
// Only the page driver supplies wall time. The other replays use the
// deterministic cycle interface, including while the handset is off.
function observe(m, driver, load) {
  const wrap = m.cwrap;
  const off = m._dct3_web_powered_off;
  const clock = m._dct3_web_rtc_now;
  const step = m._dct3_web_step;
  // In cycle-driven power-key replays, count parked budgets separately.
  // rtc_mono records only the running part of each boot.
  let parkedCycles = 0;
  let sounding = 0, now = 0, page, restarted = false, cold = true;
  function wake() {
    console.log('[rtc-start]', clock(), step(), m._dct3_web_ccont_lines());
    if (m._dct3_web_radio_registered)
      console.log('[rtc-network-start]', m._dct3_web_radio_registered());
    restarted = true;
  }
  function key(edge) {
    console.log('[rtc-key]', edge);
    const parked = off();
    m._dct3_web_power(edge);
    if (parked && !off()) wake();
  }
  if (driver) {
    globalThis.window = {};
    load(driver);
    page = window.DCT3Power.bind(m, { poweredOff: off, power: key }, () => {}, wake);
    delete globalThis.window;
  }
  m.cwrap = (name, ...args) => {
    const f = wrap(name, ...args);
    if (name === 'dct3_web_power') return edge => page ? page.button(edge, now) : key(edge);
    if (name === 'dct3_web_run_cycles') return n => {
      if (cold) {
        console.log('[rtc-cold]', clock(), step());
        cold = false;
      }
      if (page) {
        now += n / 13000;
        if (!page.poll(now) && !restarted) f(n);
        restarted = false;
      } else {
        const parked = off();
        f(n);
        if (parked && off()) parkedCycles += n;
        if (parked && !off()) wake();
      }
      const count = m._dct3_web_pcm_read(4096);
      const start = m._dct3_web_pcm_ptr();
      if (m.HEAPU8.subarray(start, start + 2 * count).some(x => x)) sounding++;
    };
    if (name === 'dct3_web_powered_off') return () => {
      const registered = m._dct3_web_radio_registered?.() ?? -1;
      console.log('[rtc-probe]', clock(), sounding, step(), f(), m._dct3_web_cycles(),
                  parkedCycles, registered);
      sounding = 0;
      return off();
    };
    return f;
  };
  process.once('beforeExit', () => {
    if (off()) {
      const result = m._dct3_web_advance_off(86400000);
      console.log('[rtc-day]', result, clock(), step(), off(), m._dct3_web_ccont_lines());
    }
  });
  return m;
}

export function installRtcProbe(dir, web, page = false) {
  const driver = page ? resolve('web/shells/power.js') : null;
  writeFileSync(join(dir, 'dct3.js'), `
const base = ${JSON.stringify(web)};
module.exports = async opts => {
  const m = await require(base + '/dct3.js')({ ...opts, locateFile: n => base + '/' + n });
  return (${observe})(m, ${JSON.stringify(driver)}, require);
};
`);
}

export function rtcFrames(log) {
  return Array.from(log.matchAll(/^\[rtc-probe\] (\d+) (\d+) (\d+) (\d) (\d+) (\d+) (-?\d+)$/gm),
    m => ({ clock: +m[1], audio: +m[2], step: +m[3], off: +m[4], cycles: +m[5],
            parkedCycles: +m[6], registered: +m[7] }));
}
