// Shared browser settings policy. The two frontends own their keys and storage.
(function () {
  "use strict";

  function blank(bytes) {
    for (let i = 0; i < bytes.length; ++i)
      if (bytes[i] !== 0 && bytes[i] !== 0xff) return false;
    return true;
  }

  function result(a, b) {
    const states = [a, b];
    if (states.includes("saved"))
      return states.includes("error") || states.includes("blank") ? "partial" : "saved";
    if (states.includes("error")) return "error";
    if (states.includes("blank")) return "blank";
    return states.includes("nochange") ? "nochange" : "off";
  }

  // A successful store accepts bytes immediately and returns true or a
  // promise for the durable write. An asynchronous store must copy the
  // view before returning, since boot can replace the heap in this turn.
  function bind(mod, core, {enabled, flashKey, serialKey, store}) {
    function region(key, size, address, generation) {
      let last, revision = 0;
      function remember() {
        ++revision;
        last = generation ? generation() : 0;
      }
      function save(force, wait) {
        if (!enabled(force) || !size || !address) return "off";
        try {
          const length = size();
          if (!length) return "off";
          const current = generation ? generation() : 0;
          if (!force && !current) return "nochange";
          const start = address();
          if (!(start > 0 && length > 0 && start + length <= mod.HEAPU8.length)) return "error";
          const bytes = mod.HEAPU8.subarray(start, start + length);
          if (blank(bytes)) return "blank";
          const accepted = store(key(), bytes);
          if (!accepted) return "error";
          // Suppress duplicate polls during a write. Retry a failed write
          // on the next poll unless a newer save or boot has superseded it.
          const attempt = ++revision;
          last = current;
          if (accepted === true) return "saved";
          function finish(ok) {
            if (!ok && attempt === revision) last = undefined;
            return ok ? "saved" : "error";
          }
          const stored = Promise.resolve(accepted).then(finish, () => finish(false));
          return wait ? stored : "saved";
        } catch (error) {
          console.warn("[DCT3] EEPROM save failed", error);
          return "error";
        }
      }
      function poll() { if (generation && generation() !== last) save(false); }
      return {remember, save, poll};
    }

    function flashAddress() {
      const ram = core.ramPtr();
      return ram && ram + core.eepromOff();
    }
    const flash = region(flashKey, core.eepromSize,
                         core.ramPtr && core.eepromOff && flashAddress, core.eepromGeneration);
    const serial = region(serialKey, core.i2cEepromSize, core.i2cEepromPtr, core.i2cEepromWrites);
    function save(force, options) {
      const waitForStorage = options?.waitForStorage === true;
      // Always try both regions, even if the first one failed.
      const a = flash.save(force, waitForStorage);
      const b = serial.save(force, waitForStorage);
      return waitForStorage ? Promise.all([a, b]).then(([x, y]) => result(x, y)) : result(a, b);
    }
    return {
      save,
      saveFlash: flash.save,
      remember() { flash.remember(); serial.remember(); },
      poll() { flash.poll(); serial.poll(); }
    };
  }
  window.DCT3Nvram = {blank, bind};
})();
