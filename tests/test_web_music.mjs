// No firmware or media files needed. The generated test frames exercise
// the MPEG container parser, not the actual decoder.
import assert from 'node:assert/strict';
import { Blob } from 'node:buffer';
import '../web/mu4.js';

const {readTrack, setTracks, stereoPlayout, capacity} = globalThis.DCT3Mu4;
function file(parts, name = 'Test.mp3') {
  return Object.assign(new Blob(parts), {name});
}
function frame(bitrate, padding = 0) {
  const bytes = new Uint8Array(Math.floor(144000 * bitrate / 44100) + padding);
  bytes.set([255, 251, (bitrate === 128 ? 0x90 : 0xa0) | padding << 1, 0]);
  return bytes;
}
const first = frame(128), next = frame(160, 1);
const seek = frame(128);
seek.set(Buffer.from("Xing"), 36);
const title = Buffer.from('Snow');
const id3 = Buffer.concat([Buffer.from([73,68,51,3,0,0,0,0,0,15]), Buffer.from('TIT2'),
  Buffer.from([0,0,0,5,0,0,0]), title]);
const footer = Buffer.alloc(128);
footer.write('TAG'); footer.write('Piano', 33);
const track = await readTrack(file([id3, seek, first, next, footer]));
assert.equal(track.title, 'Snow');
assert.equal(track.artist, 'Piano');
assert.equal(track.ms, 52);
assert.equal(track.size, 896 + first.length + next.length);
assert.equal(track.allocated, 16384);
assert.equal(track.start, id3.length + seek.length);
const named = await readTrack(file([first, next], 'Artist - Song.MP3'));
assert.equal(named.artist, 'Artist');
assert.equal(named.title, 'Song');
await assert.rejects(readTrack(file([Buffer.from('Not a song')])), /MPEG/);
await assert.rejects(readTrack(file([first, next.subarray(0, -1)])), /Incomplete/);
await assert.rejects(readTrack(file([id3.subarray(0, 16)])), /ID3/);
await assert.rejects(readTrack({size: capacity + 1}), /MiB/);

// An interrupted second file must not replace the previous volume.
let saved = [], staged = [], expected = 0;
const fake = {
  HEAPU8: new Uint8Array(8192), _malloc: () => 32, _free() {},
  _dct3_web_mu4_begin(n) { expected = n; staged = []; return 1; },
  _dct3_web_mu4_add(p, n) { staged.push(this.HEAPU8.slice(p,p+n)); return 1; },
  _dct3_web_mu4_commit() { saved = staged; return 1; },
  _dct3_web_mu4_cancel() { staged = []; },
};
await setTracks(fake, [track, named]);
assert.equal(expected, 2 * Math.ceil(track.size / 512));
assert.equal(Buffer.from(saved[0].slice(384, 403)).toString(), 'LockStream Embedded');
assert.deepEqual(Buffer.from(saved[1].slice(896)), Buffer.concat([first, next]));
await assert.rejects(setTracks(fake, [named, {...track, file: file([])}]), /changed/);
assert.equal(saved.length, 2);
assert.equal(staged.length, 0);
await setTracks(fake, []);
assert.equal(saved.length, 0);

for (const stretch of [1, 1.25, 1.55]) {
  const play = stereoPlayout();
  let input = 0, output = 0, edges = 0, previous = 0;
  for (const n of [721, 819, 1532, 1000, 16384, 435, 2205, 3011, 8192, 15568]) {
    const pcm = new Int16Array(n * 2);
    for (let i = 0; i < n; i++, input++) {
      pcm[2*i] = Math.round(16384 * Math.sin(input * Math.PI / 50));
      pcm[2*i+1] = -pcm[2*i];
    }
    play.push(pcm, stretch, (left, right) => {
      for (let j = 0; j < left.length; j++, output++) {
        assert.equal(left[j] + right[j], 0);
        if (stretch === 1)
          assert.ok(left[j] === Math.round(16384 * Math.sin(output * Math.PI / 50)) / 32768);
        if (left[j] > 0 && previous <= 0) ++edges;
        assert.ok(Math.abs(left[j] - previous) < .04);
        previous = left[j];
      }
    });
  }
  assert.ok(Math.abs(output / input - stretch) < .08);
  assert.ok(Math.abs(edges * 44100 / output - 441) < 2);
}
// Both frontends use this queue. Keep guest timing independent of Web
// Audio, discard queued output on unplug, and start with a fresh buffer.
{
  const started = [];
  const context = {
    state: 'running', currentTime: 1, destination: {},
    createBuffer(channels, n, rate) {
      assert.equal(channels, 2);
      assert.equal(rate, 44100);
      return {duration: n / rate, copyToChannel(data, i) {
        assert.equal(data.length, n);
        assert.equal(data[0], i ? -.25 : .25);
      }};
    },
    createBufferSource() {
      return {
        connect(out) { assert.equal(out, context.destination); },
        start(t) { this.at = t; started.push(this); },
        stop() { this.stopped = true; },
        disconnect() { this.disconnected = true; }
      };
    }
  };
  let frames = 0, pins = -1, wave = 0, freed = 0;
  const mod = {
    HEAPU8: new Uint8Array(128), _malloc: () => 32, _free() { ++freed; },
    _dct3_web_mu4_line_wave(p, n) {
      if (n && this.HEAPU8[p] !== 82) return 0;
      wave = n;
      return 1;
    },
    HEAP16: Int16Array.from({length:8192}, (_, i) => i % 2 ? -8192 : 8192),
    _dct3_web_mu4_pcm_read() { const n = frames; frames = 0; return n; },
    _dct3_web_mu4_pcm_rate: () => 44100, _dct3_web_mu4_pcm_ptr: () => 0,
    _dct3_web_mu4_stereo(plug) {
      if (pins < 0) return 0;
      pins = (pins & ~2) | (plug << 1);
      return 1;
    },
    _dct3_web_mu4_line_in(plug) { pins = (pins & ~4) | (plug << 2); return 1; },
    _dct3_web_mu4_install() {}, _dct3_web_mu4_jacks: () => pins
  };
  const audio = globalThis.DCT3Mu4.stereoOutput(mod, {context});
  assert.equal(audio.setHeadphones(true), false);
  const elements = {};
  const saved = globalThis.document;
  globalThis.document = {getElementById(id) {
    return elements[id] ??= {addEventListener(name, fn) { this[name] = fn; }};
  }};
  try {
    globalThis.DCT3Mu4.picker(mod, () => '5510', () => {}, audio.setHeadphones);
    assert.equal(elements['mu4-jacks'].hidden, true);
    const mono = elements['chk-headset'];
    mono.checked = true;
    globalThis.DCT3Mu4.refreshJacks();
    assert.equal(mono.checked, true); // no MU4, leave the shared control alone
    pins = 0;
    globalThis.DCT3Mu4.refreshJacks();
    assert.equal(mono.checked, false);
    pins = 1;
    globalThis.DCT3Mu4.refreshJacks();
    assert.equal(mono.checked, true);
    assert.equal(elements['mu4-jacks'].hidden, false);
    assert.match(elements['headset-label'].textContent, /Mono/);
    const stereo = elements['mu4-headphones'], line = elements['mu4-line'];
    stereo.checked = true;
    stereo.change();
    assert.equal(pins, 3);
    frames = 4096;
    audio.drain();
    assert.ok(started.length > 1 && Math.abs(started[0].at - 1.08) < 1e-6);
    for (let i = 1; i < started.length; ++i)
      assert.equal(started[i].at, started[i-1].at + started[i-1].buffer.duration);
    line.checked = true;
    line.change();
    assert.equal(pins, 7);
    const input = elements['mu4-wave'], clear = elements['mu4-wave-clear'];
    input.files = [file(['RIFF'], 'pair.wav')];
    await input.change();
    assert.equal(wave, 4);
    assert.equal(clear.disabled, false);
    input.files = [file(['bad'], 'bad.wav')];
    await input.change();
    assert.equal(wave, 4);
    assert.match(elements['mu4-wave-status'].textContent, /Still using pair.wav/);
    const source = globalThis.DCT3Mu4.setLineSource;
    await assert.rejects(source(mod, {size: 32 * 1024 * 1024 + 1}), /32 MiB/);
    await assert.rejects(source(mod, {size: 4, arrayBuffer: () => new ArrayBuffer(3)}), /changed/);
    assert.equal(wave, 4);
    assert.equal(freed, 2);
    clear.click();
    assert.equal(wave, 0);
    assert.equal(clear.disabled, true);
    assert.equal(pins, 7);
    assert.ok(started.every(source => !source.stopped));
    frames = 1024;
    stereo.checked = false;
    stereo.change();
    assert.equal(pins, 5);
    assert.equal(frames, 0);
    assert.ok(started.every(source => source.stopped && source.disconnected));
    const count = started.length;
    assert.equal(audio.setHeadphones(true), true);
    frames = 1024;
    audio.drain();
    assert.equal(started.length, count);
    frames = 1024;
    audio.drain();
    assert.ok(started.length > count);
    audio.flush();
  } finally {
    globalThis.document = saved;
    delete globalThis.DCT3Mu4.refreshJacks;
  }
}
console.log("5510 MP3 frames, metadata, atomic import, stereo continuity and plug controls passed.");
