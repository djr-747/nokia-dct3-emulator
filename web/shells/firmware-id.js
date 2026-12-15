// Preserve the EEPROM keys used by each web frontend when loading shared handset images.
(function () {
  "use strict";
  const offset = 0x811c9dc5;
  function hashRange(bytes, start, end, hash) {
    for (let i = start; i < end; ++i) hash = Math.imul(hash ^ bytes[i], 0x01000193);
    return hash;
  }
  function finish(hash, length) {
    return ((hash ^ length) >>> 0).toString(16).padStart(8, "0");
  }
  function desktop(mod, core) {
    let id = "default";
    try {
      const bytes = mod.FS.readFile("/fw.fls");
      const codeLength = Math.max(0, bytes.length - core.eepromSize());
      id = finish(hashRange(bytes, 0, codeLength, offset), codeLength);
    } catch (_) { /* Older builds can lack a readable firmware image. */ }
    return core.model() === "3315" ? id + "-3315" : id;
  }
  function mobile(mod, core) {
    try {
      const bytes = mod.FS.readFile("/fw.fls");
      const codeHash = hashRange(bytes, 0, Math.min(bytes.length, 0x40000), offset);
      // Keep the mutable 3410 game store out of the key. The EEPROM tail distinguishes factory images.
      const hash = hashRange(bytes, Math.max(0, bytes.length - 0x10000), bytes.length, codeHash);
      return ((core.model && core.model()) || "fw") + "-" + finish(hash, bytes.length);
    } catch (_) {
      return "default";
    }
  }
  window.DCT3FirmwareId = {desktop, mobile};
})();
