// Local, immutable R060/R061 inputs prepared by ./run 5510 music.
// The board uses a private working copy. No file is uploaded or written back.
(function (root) {
  "use strict";
  const residentHash = "1be63c456f2b85f931e95ca9759d6b46d1aa4586b6eb4d745b8e4c24342df666";
  const controllerHash = "07e3acdaa6262a81d93fabaf22f2facaa87a6823872fabd436f86a736424d71e";
  const maskHash = "69c1399b2e55562e47b2421abe5d9fbf9157f0ce7651ca9c7a62a5ed8c728cbc";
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

  async function install(mod, resident, factory, controller, maskrom) {
    if (!mod._dct3_web_mu4_install) throw Error("This build has no 5510 music board.");
    if (resident.byteLength !== 21578 || factory.byteLength !== 953344)
      throw Error("Use ResidentBoot.bin and the unmodified FactoryNAND.pages.bin together.");
    const boot = new Uint8Array(resident);
    const nand = new Uint8Array(factory);
    if (await sha256(boot) !== residentHash) throw Error("ResidentBoot.bin failed verification.");
    const hash = await sha256(nand);
    const revision = Object.keys(factoryHashes).find(key => factoryHashes[key] === hash);
    if (!revision) throw Error("FactoryNAND.pages.bin failed verification.");
    if (maskrom && !controller) throw Error("maskrom.bin also needs U301_MSP430.bin.");
    if (controller && !mod._dct3_web_mu4_install_images)
      throw Error("This build lacks MSP430 support.");
    const mcu = controller && new Uint8Array(controller);
    const mask = maskrom && new Uint8Array(maskrom);
    if (mcu && (mcu.length !== 16384 || await sha256(mcu) !== controllerHash))
      throw Error("U301_MSP430.bin failed verification.");
    if (mask && (mask.length !== 32768 || await sha256(mask) !== maskHash))
      throw Error("maskrom.bin failed verification.");
    const p = mod._malloc(boot.length + nand.length + (mcu?.length || 0) + (mask?.length || 0));
    if (!p) throw Error("Insufficient memory for the 5510 firmware.");
    try {
      mod.HEAPU8.set(boot, p);
      mod.HEAPU8.set(nand, p + boot.length);
      const u = p + boot.length + nand.length;
      const r = u + (mcu?.length || 0);
      if (mcu) mod.HEAPU8.set(mcu, u);
      if (mask) mod.HEAPU8.set(mask, r);
      const result = mcu
        ? mod._dct3_web_mu4_install_images(p, boot.length, p + boot.length, nand.length,
                                           u, mcu.length, mask ? r : 0, mask?.length || 0)
        : mod._dct3_web_mu4_install(p, boot.length, p + boot.length, nand.length);
      if (result !== Number(revision.slice(1))) throw Error("5510 firmware SHA-1 check failed.");
      return revision;
    } finally {
      mod._free(p);
    }
  }

  // A factory volume holds 3,894 FAT12 clusters. Reserve one cluster and
  // one directory slot for the list U101 builds on first boot.
  const sector = 512, cluster = 32 * sector, capacity = 3893 * cluster;
  const maxTracks = 511;
  const headerSize = 384 + sector;
  const busy = new WeakSet();
  const clean = s => (s || "").split("\0")[0].replace(/[\x00-\x1f\x7f]/g, " ").trim().slice(0, 100);
  const ascii = (a, i, len) => String.fromCharCode(...a.subarray(i, i + len));

  function synchsafe(a, i) {
    let n = 0;
    for (let j = i; j < i + 4; j++) {
      if (a[j] & 128) throw Error("Invalid ID3 tag.");
      n = 128 * n + a[j];
    }
    return n;
  }

  // Metadata is optional. Skip unfamiliar tag layouts intact. Never look
  // for MPEG sync inside the tag (embedded cover art often contains it).
  function id3(a, meta) {
    let start = 0;
    while (ascii(a, start, 3) === "ID3") {
      if (start + 10 > a.length) throw Error("Incomplete ID3 tag.");
      const version = a[start + 3], flags = a[start + 5];
      const end = start + 10 + synchsafe(a, start + 6);
      if (end > a.length) throw Error("Incomplete ID3 tag.");
      if ((version === 3 || version === 4) && !(flags & 0xc0)) {
        for (let i = start + 10; i + 10 <= end && a[i];) {
          const type = ascii(a, i, 4);
          const n = version === 4 ? synchsafe(a, i + 4) :
            new DataView(a.buffer, a.byteOffset + i + 4, 4).getUint32(0);
          if (n > end - i - 10) break;
          if ((type === "TIT2" || type === "TPE1") && n > 1 && !a[i + 9]) {
            const encoding = ["latin1", "utf-16le", "utf-16be", "utf-8"][a[i + 10]];
            const value = a.subarray(i + 11, i + 10 + Math.min(n, 512));
            const be = encoding === "utf-16le" && value[0] === 254 && value[1] === 255;
            if (encoding) meta[type] = clean(new TextDecoder(be ? "utf-16be" : encoding).decode(value));
          }
          i += 10 + n;
        }
      }
      start = end + (version === 4 && flags & 16 ? 10 : 0);
    }
    return start;
  }

  function parse(bytes, name) {
    const meta = {};
    let start = id3(bytes, meta), end = bytes.length;
    if (end >= 128 && ascii(bytes, end - 128, 3) === "TAG") {
      end -= 128;
      meta.TIT2 ||= clean(ascii(bytes, end + 3, 30));
      meta.TPE1 ||= clean(ascii(bytes, end + 33, 30));
    }
    if (end >= 32 && ascii(bytes, end - 32, 8) === "APETAGEX") {
      const size = new DataView(bytes.buffer, bytes.byteOffset + end - 20, 4).getUint32(0, true);
      end -= size;
      if (end >= 32 && ascii(bytes, end - 32, 8) === "APETAGEX") end -= 32;
    }
    // MPEG-1 Layer III. Walk every frame, including changes of bitrate
    // and the optional padding byte. Preserve compressed audio verbatim.
    let frames = 0, rate = 0;
    const kbps = [0, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 0];
    for (let i = start; i < end;) {
      if (i + 4 > end || bytes[i] !== 255 || (bytes[i + 1] & 254) !== 250) {
        if (frames && bytes[i] === 0 && !bytes.subarray(i, end).some(Boolean)) {
          end = i;
          break;
        }
        throw Error("Choose an intact MPEG-1 Layer III MP3. 44.1 kHz, 128 kbps stereo works best.");
      }
      const header = bytes[i + 2], bitrate = kbps[header >> 4];
      const hz = [44100, 48000, 32000][(header >> 2) & 3];
      if (!hz || !bitrate || (rate && hz !== rate)) throw Error("Invalid MP3 frame or sample rate.");
      const size = Math.floor(144000 * bitrate / hz) + ((header >> 1) & 1);
      if (i + size > end) throw Error("Incomplete MP3 frame.");
      // Omit a leading seek table just like the native no-VBR-tag encoder.
      const info = i + 4 + (bytes[i + 3] >> 6 === 3 ? 17 : 32);
      if (i === start && (["Xing", "Info"].includes(ascii(bytes, info, 4)) ||
                          ascii(bytes, i + 36, 4) === "VBRI")) start += size;
      else frames++;
      rate = hz;
      i += size;
    }
    if (frames < 2) throw Error("No playable MP3 frames.");
    const base = name.replace(/\.mp3$/i, ""), sep = base.indexOf(" - ");
    const artist = clean(sep > 0 ? base.slice(0, sep) : meta.TPE1);
    const title = clean(sep > 0 ? base.slice(sep + 3) : meta.TIT2 || base) || "Untitled";
    const ms = Math.round(frames * 1152000 / rate), size = end - start + headerSize;
    return { title, artist, ms, start, end, size, allocated: Math.ceil(size / cluster) * cluster };
  }

  async function readTrack(file) {
    if (!file.size || file.size > capacity) throw Error("Choose a non-empty MP3 under 61 MiB.");
    const track = parse(new Uint8Array(await file.arrayBuffer()), file.name);
    return { ...track, file };
  }

  // The phone reads a fixed ID3v2.3 tag then the 512-byte LSE wrapper.
  function writeHeader(bytes, track) {
    bytes.fill(0, 0, headerSize);
    const view = new DataView(bytes.buffer, bytes.byteOffset, headerSize);
    const text = (s, offset) => {
      for (let i = 0; i < s.length; i++) bytes[offset + i] = s.charCodeAt(i) > 255 ? 63 : s.charCodeAt(i);
    };
    text("ID3\x03\0\0\0\0\x02\x76", 0);
    let i = 10;
    for (const [type, value] of [["TIT2", track.title], ["TPE1", track.artist], ["TLEN", String(track.ms)]]) {
      text(type, i);
      view.setUint32(i + 4, value.length + 1);
      text(value, i + 11);
      i += 11 + value.length;
    }
    text("LockStream Embedded", 384);
    for (const [pos, value] of [[20,100], [24,512], [32,2], [36,512], [104,2], [108,19], [112,128]])
      view.setUint32(384 + pos, value, true);
  }

  async function setTracks(mod, tracks) {
    if (busy.has(mod)) throw Error("A 5510 import is already running.");
    if (tracks.length > maxTracks || tracks.reduce((n, t) => n + t.allocated, 0) > capacity)
      throw Error("The 5510 music memory is full. Remove a track and try again.");
    const pages = tracks.reduce((n, t) => n + Math.ceil(t.size / sector), 0);
    if (!mod._dct3_web_mu4_begin(pages)) throw Error("Cannot prepare the 5510 music memory.");
    busy.add(mod);
    try {
      for (const t of tracks) {
        const data = new Uint8Array(await t.file.slice(t.start, t.end).arrayBuffer());
        if (data.length + headerSize !== t.size) throw Error("The MP3 changed during import.");
        const p = mod._malloc(t.size);
        if (!p) throw Error("Insufficient browser memory for this track.");
        try {
          writeHeader(mod.HEAPU8.subarray(p, p + headerSize), t);
          mod.HEAPU8.set(data, p + headerSize);
          if (!mod._dct3_web_mu4_add(p, t.size)) throw Error("Cannot write track to 5510 memory.");
        } finally { mod._free(p); }
      }
      if (!mod._dct3_web_mu4_commit()) throw Error("Incomplete music library.");
    } finally {
      busy.delete(mod);
      mod._dct3_web_mu4_cancel();
    }
  }

  // Browser presentation only. Never change a DSP clock or the decoded
  // samples in the machine. At real time the samples pass straight through.
  // A slower browser needs more output time per input frame. WSOLA extends
  // the signal using a shared stereo splice chosen by waveform similarity,
  // so it does not pitch-shift music or insert silence between CPU slices.
  function stereoPlayout() {
    const hop = 1024, overlap = 512, search = 256;
    const pcm = new Float32Array(2 * (16384 + 3 * hop));
    const left = new Float32Array(hop), right = new Float32Array(hop);
    const fade = Float32Array.from({length: overlap}, (_, i) =>
      .5 - .5 * Math.cos(Math.PI * i / (overlap - 1)));
    let size = 0, position = 0, tail = -1;

    function match(center) {
      if (tail < 0 || center === tail) return center;
      // Normalized stereo correlation. The reference energy is common to
      // all candidates. Refine the best coarse offset to a single frame.
      let best = center, score = -Infinity;
      function scan(lo, hi, step, stride) {
        for (let k = lo; k <= hi; k += step) {
          let xy = 0, yy = 0;
          for (let i = 0; i < overlap; i += stride) {
            const p = 2 * (tail + i), q = 2 * (k + i);
            xy += pcm[p] * pcm[q] + pcm[p + 1] * pcm[q + 1];
            yy += pcm[q] * pcm[q] + pcm[q + 1] * pcm[q + 1];
          }
          const value = xy / Math.sqrt(yy + 1e-12) - Math.abs(k - center) * 1e-7;
          if (value > score) { score = value; best = k; }
        }
      }
      const lo = Math.max(0, center - search), hi = center + search;
      scan(lo, hi, 4, 4);
      score = -Infinity;
      scan(Math.max(lo, best - 3), Math.min(hi, best + 3), 1, 1);
      return best;
    }

    function push(data, stretch, emit) {
      if (data.length % 2 || size * 2 + data.length > pcm.length) throw Error("Invalid stereo block.");
      for (let i = 0; i < data.length; ++i) pcm[size * 2 + i] = data[i] / 32768;
      size += data.length / 2;
      while (Math.round(position) + hop + overlap + search <= size) {
        const at = match(Math.round(position));
        for (let i = 0; i < hop; ++i) {
          const q = 2 * (at + i);
          if (i < overlap && tail >= 0 && tail !== at) {
            const p = 2 * (tail + i), w = fade[i];
            left[i] = (1 - w) * pcm[p] + w * pcm[q];
            right[i] = (1 - w) * pcm[p + 1] + w * pcm[q + 1];
          } else {
            left[i] = pcm[q]; right[i] = pcm[q + 1];
          }
        }
        emit(left, right);
        tail = at + hop;
        position += hop / stretch;
        // Once the queue recovers, return to contiguous original samples.
        if (stretch === 1) position = tail;
      }
      const skip = Math.max(0, Math.min(tail, Math.floor(position) - search));
      pcm.copyWithin(0, 2 * skip, 2 * size);
      position -= skip;
      tail -= skip;
      size -= skip;
    }
    return {push};
  }

  // The codec has its own sample clock. Both frontends play the decoded
  // jack samples and cancel every outstanding block when the plug opens.
  function stereoOutput(mod, pcm) {
    const sources = new Set();
    let queue, next = 0, reserve = .045;

    function flush() {
      next = 0;
      reserve = .045;
      queue = null;
      for (const source of sources) {
        source.onended = null;
        source.stop();
        source.disconnect();
      }
      sources.clear();
      mod._dct3_web_mu4_pcm_read?.();
    }

    function setHeadphones(inserted) {
      if (!mod._dct3_web_mu4_stereo?.(Number(!!inserted))) return false;
      flush();
      root.DCT3Mu4.refreshJacks?.();
      return true;
    }

    function drain() {
      const n = mod._dct3_web_mu4_pcm_read?.();
      const context = pcm.context;
      if (!n || !context || context.state !== "running") return;
      const now = context.currentTime;
      if (next > now + .35) return; // bound latency during fast-forward
      if (!queue) {
        queue = stereoPlayout();
        next = now + .08;
      } else if (next < now) {
        // A late host can grow its reserve without penalizing a host
        // that runs at real time. Catch up on the next audio block.
        reserve = Math.min(.18, reserve + .035);
        next = now + .045;
      }
      const stretch = Math.min(1.65, 1 + Math.max(0, reserve - (next - now)) * 6);
      const base = mod._dct3_web_mu4_pcm_ptr() >>> 1;
      const rate = mod._dct3_web_mu4_pcm_rate();
      queue.push(mod.HEAP16.subarray(base, base + n * 2), stretch, (left, right) => {
        const block = context.createBuffer(2, left.length, rate);
        block.copyToChannel(left, 0);
        block.copyToChannel(right, 1);
        const source = context.createBufferSource();
        source.buffer = block;
        source.connect(context.destination);
        source.onended = () => { source.disconnect(); sources.delete(source); };
        sources.add(source);
        source.start(next);
        next += block.duration;
      });
    }
    return {flush, drain, setHeadphones};
  }

  async function setLineSource(mod, file) {
    if (!file.size || file.size > 32 * 1024 * 1024)
      throw Error("Choose a non-empty WAV up to 32 MiB.");
    const bytes = new Uint8Array(await file.arrayBuffer());
    if (bytes.length !== file.size) throw Error("The WAV changed while loading.");
    const p = mod._malloc(bytes.length);
    if (!p) throw Error("Insufficient memory for this WAV.");
    try {
      mod.HEAPU8.set(bytes, p);
      if (!mod._dct3_web_mu4_line_wave(p, bytes.length))
        throw Error("Choose a 44.1 kHz stereo 16-bit PCM WAV with the board attached.");
    } finally {
      mod._free(p);
    }
  }

  function lineSource(mod) {
    const input = document.getElementById("mu4-wave");
    const clear = document.getElementById("mu4-wave-clear");
    const status = document.getElementById("mu4-wave-status");
    if (!input || !clear || !status || !mod._dct3_web_mu4_line_wave) return;
    let source = "";
    input.addEventListener("change", async () => {
      const file = input.files[0];
      if (!file) return;
      input.value = "";
      input.disabled = clear.disabled = true;
      try {
        await setLineSource(mod, file);
        source = file.name;
        status.textContent = "Looping " + source + " when line-in is selected.";
      } catch (error) {
        status.textContent = error.message + (source ? " Still using " + source + "." : "");
      } finally {
        input.disabled = false;
        clear.disabled = !source;
      }
    });
    clear.addEventListener("click", () => {
      if (mod._dct3_web_mu4_line_wave(0, 0)) {
        source = "";
        status.textContent = "No signal";
        clear.disabled = true;
      }
    });
  }

  function picker(mod, model, reboot, setStereo) {
    const input = document.getElementById("mu4-files");
    const status = document.getElementById("mu4-status");
    if (!input || !status) return;
    if (!mod._dct3_web_mu4_install) {
      input.disabled = true;
      status.textContent = "This build has no 5510 music board.";
      return;
    }
    const jacks = document.getElementById("mu4-jacks");
    const headset = document.getElementById("headset-label");
    const mono = document.getElementById("chk-headset");
    const headphones = document.getElementById("mu4-headphones");
    const line = document.getElementById("mu4-line");
    if (jacks && headphones && line && mod._dct3_web_mu4_jacks) {
      const update = () => {
        const pins = mod._dct3_web_mu4_jacks();
        jacks.hidden = pins < 0;
        if (headset) headset.textContent = pins < 0 ? "Headset connected" : "Mono headset (HDC-5)";
        // The existing headset control also serves phones without MU4.
        if (mono && pins >= 0) mono.checked = !!(pins & 1);
        headphones.checked = pins >= 0 && !!(pins & 2);
        line.checked = pins >= 0 && !!(pins & 4);
      };
      headphones.addEventListener("change", () => {
        if (setStereo) setStereo(headphones.checked);
        else mod._dct3_web_mu4_stereo(Number(headphones.checked));
        update();
      });
      line.addEventListener("change", () => {
        mod._dct3_web_mu4_line_in(Number(line.checked));
        update();
      });
      root.DCT3Mu4.refreshJacks = update;
      lineSource(mod);
      update();
    }
    input.addEventListener("change", async () => {
      const files = Array.from(input.files);
      if (!files.length) return;
      input.value = "";
      input.disabled = true;
      try {
        const resident = files.find(f => f.size === 21578);
        const factory = files.find(f => f.size === 953344);
        const controller = files.find(f => f.size === 16384);
        const mask = files.find(f => f.size === 32768);
        if (!resident || !factory || files.length !== 2 + Number(!!controller) + Number(!!mask))
          throw Error("Choose the resident and factory files, with optional controller and mask ROM.");
        const rev = await install(mod, await resident.arrayBuffer(), await factory.arrayBuffer(),
                                  await controller?.arrayBuffer(), await mask?.arrayBuffer());
        if (model() === "5510") reboot();
        root.DCT3Mu4.refreshJacks?.();
        const mode = mask ? "MSP430 and DSP mask ROM" : controller ? "MSP430" : "controller HLE";
        status.textContent = "Verified " + rev + " with " + mode + " for this tab.";
      } catch (error) {
        status.textContent = error.message;
      } finally {
        input.disabled = false;
      }
    });
  }

  root.DCT3Mu4 = { install, picker, readTrack, setTracks, setLineSource, capacity, maxTracks, stereoPlayout, stereoOutput };
})(globalThis);
