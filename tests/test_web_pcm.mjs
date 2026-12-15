// Isolated DCT3 key tones are shorter than a 2,048-sample codec block.
import assert from "node:assert/strict";
import "../web/pcm.js";

const events = new EventTarget();
globalThis.addEventListener = events.addEventListener.bind(events);
globalThis.removeEventListener = events.removeEventListener.bind(events);
const nodes = [];
globalThis.AudioContext = class {
  currentTime = 1;
  state = "suspended";
  async resume() { this.state = "running"; }
  async suspend() { this.state = "suspended"; }
  createBuffer(channels, length, rate) {
    assert.equal(channels, 1);
    const data = new Float32Array(length);
    return {duration: length / rate, rate, getChannelData: () => data};
  }
  createBufferSource() {
    return {
      connect() {}, disconnect() { this.disconnected = true; },
      stop() { this.stopped = true; },
      start(time) { this.when = time; nodes.push(this); }
    };
  }
};

const mod = {HEAP16: new Int16Array(2050)};
let rate = 8000;
const blocks = [];
const output = DCT3PCM.create(mod, {
  pcmRate: () => rate, pcmPtr: () => 4,
  pcmRead(max) {
    if (!blocks.length) return 0;
    const [length, sample] = blocks.shift();
    assert.ok(length <= max);
    mod.HEAP16.fill(sample, 2, length + 2);
    return length;
  }
});
blocks.push([2048, 16384], [80, 1]);
output.drain();
assert.equal(blocks.length, 0);
output.start();
const clock = output.context;
assert.equal(clock.state, "running");
blocks.push([720, -16384]);
output.drain();
assert.equal(nodes.length, 1);
assert.equal(nodes[0].when, 1.018);
assert.equal(nodes[0].buffer.getChannelData(0)[0], -0.5);
assert.equal(nodes[0].buffer.duration, 0.09);
clock.currentTime += 0.05;
blocks.push([160, 8192]);
output.drain();
assert.equal(nodes[1].when, nodes[0].when + nodes[0].buffer.duration);
nodes[0].onended();
assert.ok(nodes[0].disconnected);
blocks.push([90, 1]);
output.stop();
assert.equal(output.context, null);
assert.equal(nodes[0].stopped, undefined);
assert.ok(nodes[1].stopped && nodes[1].disconnected);
assert.equal(blocks.length, 0);
events.dispatchEvent(new Event("touchend"));
assert.equal(clock.state, "suspended");
output.start();
clock.state = "interrupted";
events.dispatchEvent(new Event("touchend"));
assert.equal(clock.state, "running");
rate = 48000;
blocks.push([960, 0]);
output.drain();
assert.equal(nodes.length, 2);
blocks.push([960, 2]);
output.drain();
assert.equal(nodes[2].buffer.rate, 48000);
assert.equal(nodes[2].when, clock.currentTime + 0.018);
output.flush();
assert.ok(nodes[2].stopped);
console.log("Web PCM passed at 8 and 48 kHz, including interruption and mute.");
