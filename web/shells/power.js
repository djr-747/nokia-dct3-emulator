// Both shells stop submitting CPU budgets at the regulator cut. Keep the
// CCONT clock on elapsed host time until the next RTC or power-key start.
(function () {
  // Both layouts may override their normal cold-boot clock for a
  // replay. Restrict URL input to these two unsigned decimal settings.
  function settings(search = window.location?.search) {
    const query = new URLSearchParams(search);
    function number(name, max) {
      const value = query.get(name);
      if (value === null) return null;
      if (!/^\d+$/.test(value) || Number(value) > max || query.getAll(name).length !== 1)
        throw new RangeError(name + " expects one integer from 0 to " + max);
      return String(Number(value));
    }
    const seconds = number("rtcSeconds", 86399);
    const delay = number("powerOnAfterMs", 0xffffffff);
    return { seconds, delay, scripted: seconds !== null || delay !== null };
  }

  function boot(core, options = settings()) {
    const { seconds, delay } = typeof options === "string" ? settings(options) : options;
    if (seconds !== null) {
      core.setEnv("RTC_SYSTEM_TIME", "1");
      core.setEnv("RTC_SYSTEM_TIME_SECONDS", seconds);
    }
    if (delay !== null) core.setEnv("POWER_ON_AFTER_MS", delay);
    return core.boot();
  }

  function bind(mod, core, shutdown, wake) {
    let last = null;
    function poll(now, key = false) {
      const ms = Math.floor(now);
      if (last === null) {
        if (!core.poweredOff?.()) return false;
        last = ms;
        shutdown();
      }
      // Keep fractional frame time by subtracting absolute millisecond
      // readings. Background tabs may resume after the alarm minute.
      let started = 0;
      do {
        const dt = Math.min(0xffffffff, Math.max(0, ms - last));
        started = mod._dct3_web_advance_off?.(dt) ?? 0;
        if (started < 0) throw new Error("Battery power-on failed");
        last += dt;
      } while (!started && last < ms);
      if (!started && !key) return true;
      if (!started && mod._dct3_web_warm_reset() !== 0)
        throw new Error("Power-key startup failed");
      last = null;
      wake();
      return false;
    }
    function button(down, now = performance.now()) {
      if (down) poll(now, true);
      if (last === null) core.power(down ? 1 : 0);
    }
    return { poll, button, reset() { last = null; }, get parked() { return last !== null; } };
  }
  window.DCT3Power = { bind, boot, settings };
})();
