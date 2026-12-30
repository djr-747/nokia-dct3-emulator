// Per-model shell loader. In vector shell directories, handset.svg is the
// editable source for artwork, LCD outline, key contours and backlit legends.
// Rebuild the shared SDL and browser assets with make handset-shells.
// Photo variants register their layout through photo.js and use locally installed images.
//
// This file is just the LOADER + manifest. It defines the registry + helper, then
// pulls each unit in (parser-blocking, so window.DCT3_SHELLS is fully populated
// before main.js runs). main.js picks one by matching the folder name against the
// detected model (exact, then substring) in pickShell().
//
// === Calibrating a photographic shell ===
//   1. Drop a folder under web/shells/<model>/ with its photo (+ optional mask).
//   2. Add a shell.js there that calls registerShell("<model>", { ... }).
//   3. Add "<model>" to DCT3_SHELL_MANIFEST below.
//   4. Calibrate in-page: View = device shell, then "⚙ Edit zones" — drag/resize the
//      hit-zones (and the LCD rect) onto the real buttons, "Export shell.js", and save
//      the result over web/shells/<model>/shell.js. No re-measuring by hand.
//
// Coordinate space: the body box (the photo scaled to `w`×`h` design px). Every
// lcd/zone rect is in that space; the shell layer scales the whole box to fit the
// column. Keys use the emulator's LOGICAL labels (KK in main.js): up, down, soft1,
// soft2, send, end, 0-9, *, #, pwr, volup, voldown. `pwr` is routed through the real
// power path (tap = momentary, hold ≈ power off); every other key through the normal
// keypad matrix — so shell input is identical to the grid keypad/keyboard.
window.DCT3_SHELLS = window.DCT3_SHELLS || {};
window.DCT3_PHOTO_SHELLS = {};
window.DCT3ShellPhotos = (() => {
  const unavailable = new Set();
  return {
    pick(model) {
      return unavailable.has(model) ? undefined : window.DCT3_PHOTO_SHELLS[model];
    },
    watch(model, def, body, fallback) {
      if (def !== window.DCT3_PHOTO_SHELLS[model]) return;
      const onError = () => {
        if (unavailable.has(model)) return;
        unavailable.add(model);
        fallback();
      };
      body.addEventListener("error", onError, {once: true});
      const mask = new Image();
      mask.addEventListener("error", onError, {once: true});
      mask.src = (window.DCT3_SHELL_PREFIX || "") + def.mask;
    }
  };
})();
window.registerShell = function (name, def) { window.DCT3_SHELLS[name] = def; };

// Folder names, matched against the detected model. Order = substring-match priority.
window.DCT3_SHELL_MANIFEST = ["3310", "3330", "3410", "5210", "5510", "3350", "8850", "8855", "8890", "8210", "3315", "8290", "8250", "7110", "8810", "6130", "6150", "5110", "5130", "5190", "5110i", "6110", "6190", "3210", "6210", "6250", "2100", "3610"];
// A colour variant follows its parent in the manifest and registers its own finish.
window.DCT3_SHELL_ALIASES = { "3390": "3310", "3395": "3310" };
// Path prefix to the web root. "" when loaded from /web/; pages nested deeper (e.g.
// /web/next/) set window.DCT3_SHELL_PREFIX = "../" before this script so the unit +
// asset URLs resolve. Consumers (main.js) prefix def.img/def.mask with the same value.
(function (v, p) {
  document.write('<scr' + 'ipt src="' + p + 'shells/render.js?v=' + v + '"></scr' + 'ipt>');
  document.write('<scr' + 'ipt src="' + p + 'shells/input.js?v=' + v + '"></scr' + 'ipt>');
  document.write('<scr' + 'ipt src="' + p + 'shells/power.js?v=' + v + '"></scr' + 'ipt>');
  document.write('<scr' + 'ipt src="' + p + 'shells/supply.js?v=' + v + '"></scr' + 'ipt>');
  document.write('<scr' + 'ipt src="' + p + 'shells/pacing.js?v=' + v + '"></scr' + 'ipt>');
  document.write('<scr' + 'ipt src="' + p + 'shells/firmware-id.js?v=' + v + '"></scr' + 'ipt>');
  document.write('<scr' + 'ipt src="' + p + 'shells/nvram.js?v=' + v + '"></scr' + 'ipt>');
  document.write('<scr' + 'ipt src="' + p + 'shells/nhm5.js?v=' + v + '"></scr' + 'ipt>');
  document.write('<scr' + 'ipt src="' + p + 'shells/slide.js?v=' + v + '"></scr' + 'ipt>');
  ["3310", "3410", "5210"].forEach(function (m) {
    document.write('<scr' + 'ipt src="' + p + 'shells/' + m + '/photo.js?v=' + v + '"></scr' + 'ipt>');
  });
  window.DCT3_SHELL_MANIFEST.forEach(function (m) {
    document.write('<scr' + 'ipt src="' + p + 'shells/' + m + '/shell.js?v=' + v + '"></scr' + 'ipt>');
  });
})(Date.now(), window.DCT3_SHELL_PREFIX || "");
