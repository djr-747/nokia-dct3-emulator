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
console.log("5510 MP3 frames, metadata, atomic import and stereo continuity passed.");
