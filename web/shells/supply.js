// The board supplies its initial sense values at cold boot. A display
// refresh must never feed a reading back into the charge model.
(function () {
  function battery(core, { pageDefault = false, format = String } = {}) {
    const slider = document.getElementById("sl-battery");
    const out = document.getElementById("out-battery");
    let manual = null, displayed = null, ready = false;

    function refresh() {
      if (!slider) return;
      const value = (ready ? core.getBattery?.() : null) ?? slider.valueAsNumber;
      if (displayed === value) return;
      displayed = value;
      slider.valueAsNumber = value;
      if (out) out.textContent = format(value);
    }

    slider?.addEventListener("input", () => {
      manual = slider.valueAsNumber;
      if (ready) core.setBattery?.(manual);
      displayed = null;
      refresh();
    });

    function boot(scripted) {
      if (!slider) return;
      ready = true;
      const start = manual ?? (pageDefault && !scripted ? Number(slider.defaultValue) : null);
      if (start !== null) core.setBattery?.(start);
      refresh();
    }

    return { boot, refresh };
  }

  window.DCT3Supply = { battery };
})();
