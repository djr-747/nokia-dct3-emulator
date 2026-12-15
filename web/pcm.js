// Host playout for the handset's mono output. The codec can stop clocking
// between keys, so there may never be a second buffer to prime the first one.
(function (root) {
  "use strict";
  function create(mod, api) {
    const active = new Set();
    let next = 0, context = null, enabled = false;

    // A tap can also bring iOS audio back after an interruption. Keep
    // resume() in the user gesture, before any async work starts.
    function resume() {
      if (!enabled || context.state === "running") return;
      context.resume().catch(error => console.warn("Audio resume failed", error));
    }
    const gestures = ["pointerup", "touchend", "keydown"];
    function start() {
      if (!context || context.state === "closed") {
        const Audio = root.AudioContext || root.webkitAudioContext;
        if (!Audio) throw new Error("Web Audio is unavailable.");
        context = new Audio({latencyHint: "interactive"});
      }
      enabled = true;
      for (const event of gestures) root.addEventListener(event, resume, true);
      resume();
    }
    function stop() {
      enabled = false;
      for (const event of gestures) root.removeEventListener(event, resume, true);
      flush();
      if (context && context.state !== "closed") context.suspend().catch(() => {});
    }
    function drain() {
      if (!api.pcmRead) return;
      const rate = api.pcmRate?.() || 0;
      const play = enabled && context?.state === "running" && rate > 0;
      const offset = play ? api.pcmPtr() >>> 1 : 0;
      for (;;) {
        const count = api.pcmRead(2048);
        if (count <= 0) return;
        if (play) {
          const now = context.currentTime;
          const samples = mod.HEAP16.subarray(offset, offset + count);
          // Silent mixer frames need no nodes. Do not build a backlog of
          // boot audio during fast forward. Keep consecutive speech frames
          // together on the audio clock even when display frames vary.
          if (next < now + 0.090 && samples.some(nonzero)) {
            const buffer = context.createBuffer(1, count, rate);
            const output = buffer.getChannelData(0);
            for (let i = 0; i < count; ++i) output[i] = samples[i] / 32768;
            const source = context.createBufferSource();
            source.buffer = buffer;
            source.connect(context.destination);
            source.onended = () => { source.disconnect(); active.delete(source); };
            active.add(source);
            if (next <= now) next = now + 0.018;
            source.start(next);
            next += buffer.duration;
          } else if (next > now && next < now + 0.090) {
            next += count / rate;
          }
        }
        if (count < 2048) return;
      }
    }
    function nonzero(value) { return value !== 0; }
    function flush() {
      for (const source of active) {
        source.onended = null;
        source.stop();
        source.disconnect();
      }
      active.clear();
      next = 0;
      if (api.pcmRead) while (api.pcmRead(2048) === 2048) { /* discard */ }
    }
    return {start, stop, drain, flush, get context() { return enabled ? context : null; }};
  }
  root.DCT3PCM = {create};
})(globalThis);
