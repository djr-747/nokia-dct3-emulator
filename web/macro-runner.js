/* Shared DCT3 macro vocabulary and timing.
 *
 * The browser runner and tools/nav.mjs both use this file. A macro is a list
 * of logical key labels with a delay in emulated frames after each item. One
 * frame is the same 216,667-cycle slice used by the cycle-paced harness.
 */
(function (root, factory) {
  if (typeof module === "object" && module.exports) module.exports = factory();
  else root.DCT3Macro = factory();
}(typeof self !== "undefined" ? self : this, function () {
  "use strict";

  var FRAME_CYCLES = 216667;
  var FRAME_MS = 1000 / 60;
  var DEFAULT_FRAMES = 45;

  // These ids are the public logical-key contract in model.h. The firmware
  // profile resolves the id to the active phone's physical matrix.
  var KEY_IDS = Object.freeze({
    none: 0,
    "0": 1, "1": 2, "2": 3, "3": 4, "4": 5,
    "5": 6, "6": 7, "7": 8, "8": 9, "9": 10,
    "*": 11, "#": 12,
    up: 13, down: 14,
    soft1: 15, soft2: 16, send: 17, end: 18,
    volup: 19, voldown: 20, pwr: 21,
    wheelup: 22, wheeldown: 23, wheelpress: 24,
    // Names used by the older harness and the 3310's printed soft keys.
    menu: 15, c: 16, names: 16,
    // 5510 QWERTY board (model.h KK_A..KK_SLASH). Letter labels are
    // UPPERCASE: lowercase 'c' above is the Names/Clear alias (soft2) and old
    // macros/bundles depend on it, so every letter uses capitals. In nav
    // scripts: ... -- A B C ... shift chr space radio player plus comma dot ...
    A: 25, B: 26, C: 27, D: 28, E: 29, F: 30, G: 31, H: 32, I: 33,
    J: 34, K: 35, L: 36, M: 37, N: 38, O: 39, P: 40,
    Q: 41, R: 42, S: 43, T: 44, U: 45, V: 46, W: 47,
    X: 48, Y: 49, Z: 50,
    space: 51, shift: 52, chr: 53, radio: 54, player: 55,
    plus: 56, comma: 57, dot: 58, colon: 59, question: 60, slash: 61
  });

  function finitePositive(value, fallback) {
    var n = Number(value);
    return Number.isFinite(n) && n > 0 ? n : fallback;
  }

  function parseToken(token, defaultFrames) {
    var raw = String(token == null ? "" : token);
    var at = raw.indexOf("@");
    var key = at >= 0 ? raw.slice(0, at) : raw;
    var frames = at >= 0 ? finitePositive(raw.slice(at + 1), defaultFrames || DEFAULT_FRAMES)
                         : (defaultFrames || DEFAULT_FRAMES);
    return { key: key, frames: frames };
  }

  function normalizeSteps(steps, defaultFrames) {
    var fallback = defaultFrames || DEFAULT_FRAMES;
    return (Array.isArray(steps) ? steps : []).map(function (step) {
      if (typeof step === "string") return parseToken(step, fallback);
      if (!step || typeof step !== "object") return { key: "", frames: fallback };
      return {
        key: String(step.key == null ? "" : step.key),
        frames: finitePositive(step.frames, fallback)
      };
    });
  }

  function macroToTokens(definition, defaultFrames) {
    var fallback = defaultFrames || DEFAULT_FRAMES;
    var tokens = [];
    var startup = Number(definition && definition.startupFrames);
    if (Number.isFinite(startup) && startup > 0) tokens.push("wait@" + startup);
    normalizeSteps(definition && definition.steps, fallback).forEach(function (step) {
      tokens.push(step.key + "@" + step.frames);
    });
    return tokens;
  }

  // Wall-clock scheduler for the browser. The emulator itself advances in
  // real time, so 216,667 cycles correspond to one 60 Hz frame at 13 MHz.
  // The caller owns the animation loop and calls pump() once per frame.
  function createTimedRunner(steps, options) {
    options = options || {};
    var events = normalizeSteps(steps, options.defaultFrames || DEFAULT_FRAMES);
    var startDelay = finitePositive(options.startDelayFrames, 0);
    var press = typeof options.press === "function" ? options.press : function () {};
    var onComplete = typeof options.onComplete === "function" ? options.onComplete : function () {};
    var index = 0;
    var due = 0;
    var started = false;
    var complete = false;

    function start(now) {
      index = 0;
      complete = false;
      started = true;
      due = Number(now) + startDelay * FRAME_MS;
      if (!events.length) {
        complete = true;
        onComplete();
      }
      return api;
    }

    function pump(now) {
      if (!started || complete) return api;
      var current = Number(now);
      var guard = 0;
      while (index < events.length && current >= due && guard++ < 100) {
        var event = events[index++];
        if (event.key && event.key !== "wait") press(event.key, event);
        due += event.frames * FRAME_MS;
      }
      if (index >= events.length) {
        complete = true;
        onComplete();
      }
      return api;
    }

    function cancel() {
      started = false;
      complete = true;
      index = events.length;
      return api;
    }

    var api = {
      events: events,
      start: start,
      pump: pump,
      cancel: cancel,
      get index() { return index; },
      get done() { return complete; }
    };
    return api;
  }

  return {
    FRAME_CYCLES: FRAME_CYCLES,
    FRAME_MS: FRAME_MS,
    DEFAULT_FRAMES: DEFAULT_FRAMES,
    KEY_IDS: KEY_IDS,
    parseToken: parseToken,
    normalizeSteps: normalizeSteps,
    macroToTokens: macroToTokens,
    createTimedRunner: createTimedRunner
  };
}));
