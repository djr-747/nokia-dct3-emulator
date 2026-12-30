/* Same decoded SIR bytes as the native PTY. Pump between WASM batches.
 * A write supplies one burst and succeeds only if it all fits. */
(function (root, factory) {
  if (typeof module === "object" && module.exports) module.exports = factory();
  else root.DCT3IrdaPort = factory();
}(typeof self !== "undefined" ? self : this, function () {
  "use strict";

  const clients = new WeakMap();
  const empty = new Uint8Array(0);

  function available(M) {
    return !!M?._dct3_web_irda_capacity?.();
  }

  function open(M) {
    if (!available(M)) throw Error("This handset has no supported infrared port");
    const capacity = M._dct3_web_irda_capacity();
    const ptr = M._dct3_web_irda_open();
    if (!ptr) throw Error("Could not attach the infrared peer");
    // Loading a different board can dispose of the C buffer. An older
    // handle must never write into, or close, a replacement session.
    const token = {};
    clients.set(M, token);

    function baud() {
      const speed = clients.get(M) === token ? M._dct3_web_irda_baud() : -1;
      if (speed === -2) throw Error("Infrared transmit queue overflow");
      if (speed < 0) throw Error("Infrared port is closed");
      return speed;
    }

    return {
      get baud() { return baud(); },
      read() {
        baud();
        const size = M._dct3_web_irda_read();
        return size ? M.HEAPU8.slice(ptr, ptr + size) : empty;
      },
      write(bytes) {
        if (!(bytes instanceof Uint8Array) || !bytes.length || bytes.length > capacity)
          throw RangeError("Invalid infrared burst");
        if (!baud()) return false;
        M.HEAPU8.set(bytes, ptr);
        return M._dct3_web_irda_write(bytes.length) === bytes.length;
      },
      close() {
        if (clients.get(M) !== token) return;
        if (!M._dct3_web_irda_close()) throw Error("Could not detach the infrared peer");
        clients.delete(M);
      }
    };
  }

  return { available, open };
}));
