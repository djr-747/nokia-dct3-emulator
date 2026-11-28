/* Consumer macros shared by the browser and the headless navigation harness. */
(function (root, factory) {
  if (typeof module === "object" && module.exports) module.exports = factory();
  else root.DCT3_MACRO_CATALOG = factory();
}(typeof self !== "undefined" ? self : this, function () {
  "use strict";

  return {
    version: 1,
    defaults: { perFrames: 45 },
    macros: {
      "snake-ii": {
        label: "Snake II",
        model: "3410",
        // The browser has already crossed the boot instruction threshold when
        // the macro starts. This short settle lets the 3410 reach its home
        // screen before the first Menu press.
        startupFrames: 240,
        steps: [
          { key: "menu", frames: 45 },
          { key: "down", frames: 45 },
          { key: "down", frames: 45 },
          { key: "down", frames: 45 },
          { key: "down", frames: 45 },
          { key: "down", frames: 45 },
          { key: "down", frames: 45 },
          { key: "menu", frames: 45 },
          { key: "menu", frames: 45 },
          { key: "menu", frames: 45 },
          { key: "wait", frames: 300 },
          { key: "menu", frames: 45 },
          { key: "wait", frames: 120 }
        ]
      }
    }
  };
}));
