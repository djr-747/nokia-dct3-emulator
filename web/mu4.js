// Local, immutable R060/R061 inputs prepared by ./run 5510 music.
// The board uses a private working copy. No file is uploaded or written back.
(function (root) {
  "use strict";
  const residentHash = "1be63c456f2b85f931e95ca9759d6b46d1aa4586b6eb4d745b8e4c24342df666";
  const factoryHashes = {
    R060: "6392f4a9196221b878104581b418cd623ef62c42c2776460a8a9eb4393d5775b",
    R061: "e448458638ae0b15e272edff57746333a2739f16311f3ec2c9fe3a3922166930",
  };

  async function sha256(bytes) {
    if (!root.crypto || !root.crypto.subtle)
      throw Error("Open the emulator over HTTPS or localhost to verify the 5510 files.");
    const hash = await root.crypto.subtle.digest("SHA-256", bytes);
    return Array.from(new Uint8Array(hash), b => b.toString(16).padStart(2, "0")).join("");
  }

  async function install(mod, resident, factory) {
    if (!mod._dct3_web_mu4_install) throw Error("This build has no 5510 music board.");
    if (resident.byteLength !== 21578 || factory.byteLength !== 953344)
      throw Error("Use ResidentBoot.bin and the unmodified FactoryNAND.pages.bin together.");
    const boot = new Uint8Array(resident);
    const nand = new Uint8Array(factory);
    if (await sha256(boot) !== residentHash) throw Error("ResidentBoot.bin failed verification.");
    const hash = await sha256(nand);
    const revision = Object.keys(factoryHashes).find(key => factoryHashes[key] === hash);
    if (!revision) throw Error("FactoryNAND.pages.bin failed verification.");
    const p = mod._malloc(boot.length + nand.length);
    if (!p) throw Error("Insufficient memory for the 5510 firmware.");
    try {
      mod.HEAPU8.set(boot, p);
      mod.HEAPU8.set(nand, p + boot.length);
      const result = mod._dct3_web_mu4_install(p, boot.length, p + boot.length, nand.length);
      if (result !== Number(revision.slice(1))) throw Error("5510 firmware SHA-1 check failed.");
      return revision;
    } finally {
      mod._free(p);
    }
  }

  function picker(mod, model, reboot) {
    const input = document.getElementById("mu4-files");
    const status = document.getElementById("mu4-status");
    if (!input || !status) return;
    if (!mod._dct3_web_mu4_install) {
      input.disabled = true;
      status.textContent = "This build has no 5510 music board.";
      return;
    }
    input.addEventListener("change", async () => {
      const files = Array.from(input.files);
      if (!files.length) return;
      input.value = "";
      input.disabled = true;
      try {
        const resident = files.find(f => f.size === 21578);
        const factory = files.find(f => f.size === 953344);
        if (files.length !== 2 || !resident || !factory)
          throw Error("Choose ResidentBoot.bin and FactoryNAND.pages.bin together.");
        const rev = await install(mod, await resident.arrayBuffer(), await factory.arrayBuffer());
        if (model() === "5510") reboot();
        status.textContent = "Verified " + rev + " for this tab.";
      } catch (error) {
        status.textContent = error.message;
      } finally {
        input.disabled = false;
      }
    });
  }

  root.DCT3Mu4 = { install, picker };
})(globalThis);
