// NHM-5 flash is common to the 3310 and 3315. Select the physical handset before boot.
(function () {
  "use strict";
  function bind(mod, core, reboot) {
    const panel = document.getElementById("nhm5-variant");
    const select = document.getElementById("nhm5-handset");
    const input = document.getElementById("nhm5-eeprom");
    const status = document.getElementById("nhm5-eeprom-status");
    let pending = null, ticket = 0, identity;

    if (select) select.addEventListener("change", () => {
      ++ticket;
      mod._dct3_web_select_nhm5_variant(select.value === "3315" ? 1 : 0);
      reboot();
    });
    if (input) input.addEventListener("change", async () => {
      const file = input.files && input.files[0];
      if (!file || core.model() !== "3315") return;
      const request = ++ticket, owner = identity;
      try {
        const bytes = new Uint8Array(await file.arrayBuffer());
        if (request !== ticket || core.model() !== "3315") return;
        if (bytes.length !== core.eepromSize())
          throw new Error("Expected a " + core.eepromSize() + "-byte EEPROM partition.");
        pending = {owner, bytes};
        status.textContent = file.name;
        reboot();
      } catch (error) {
        if (request === ticket) status.textContent = error.message;
      }
    });
    return function afterBoot(firmwareId, persistImported) {
      if (identity !== firmwareId) {
        ++ticket;
        if (identity && (identity.endsWith("-3315") || firmwareId.endsWith("-3315"))) {
          const file = document.getElementById("eeprom-file");
          const name = document.getElementById("eeprom-file-name");
          if (file) file.value = "";
          if (name) name.textContent = "";
        }
      }
      identity = firmwareId;
      const model = core.model();
      if (panel) panel.hidden = !(mod._dct3_web_nhm5_variant_available && mod._dct3_web_nhm5_variant_available());
      if (select) select.value = model === "3315" ? "3315" : "3310";
      if (input) input.parentElement.hidden = model !== "3315";
      if (model === "3315" && pending && pending.owner === firmwareId) {
        mod.HEAPU8.set(pending.bytes, core.ramPtr() + core.eepromOff());
        if (persistImported && persistImported()) pending = null;
      } else if (model !== "3315" || pending) {
        pending = null;
        ++ticket;
        if (input) input.value = "";
        if (status) status.textContent = "";
      }
    };
  }
  window.DCT3Nhm5 = {bind};
})();
