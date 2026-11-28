#!/usr/bin/env python3
"""Generate recording-free diagnostic audio; never read a handset or audio file.

Requires the system libgsm runtime. Output data is released under the project's
GPLv2 terms. The waveform is synthesized here; no speech, music, conformance
vector, microphone recording or firmware supplies its content.
"""
import argparse
import array
import ctypes
import ctypes.util
import hashlib
import io
import json
import math
from pathlib import Path
import sys
import wave

RATE = 8000
DEFAULT_SECONDS = 24
ASSETS = ('fish.fr', 'fish_dec.wav', 'fish_8k.s16', 'fish_8k.wav',
          'accept_dl.fr', 'accept_dl.s16', 'accept_ul.s16')


def pcm_bytes(samples):
    values = array.array('h', samples)
    if sys.byteorder != 'little':
        values.byteswap()
    return values.tobytes()


def wav_bytes(samples):
    stream = io.BytesIO()
    with wave.open(stream, 'wb') as output:
        output.setnchannels(1)
        output.setsampwidth(2)
        output.setframerate(RATE)
        output.writeframes(pcm_bytes(samples))
    return stream.getvalue()


def waveform(seconds, tone=None):
    if not 4 <= seconds <= 120:
        raise ValueError('duration must be 4..120 seconds')
    result = []
    phase = 0.0
    state = 0x13579bdf
    filtered = 0.0
    for n in range(RATE * seconds):
        t = n / RATE
        if tone is not None:
            value = 12000 * math.sin(2 * math.pi * tone * t)
        else:
            # Changing pitch/envelope plus low-level shaped noise provide a
            # non-stationary timing probe without imitating a recorded voice.
            frequency = 115 + 70 * (0.5 + 0.5 * math.sin(2 * math.pi * .137 * t))
            phase += 2 * math.pi * frequency / RATE
            envelope = .35 + .65 * (.5 + .5 * math.sin(2 * math.pi * 1.7 * t))
            state = (1664525 * state + 1013904223) & 0xffffffff
            filtered = .9 * filtered + .1 * (((state >> 16) - 32768) / 32768)
            value = 6500 * envelope * (math.sin(phase) + .4 * math.sin(2 * phase) +
                                      .15 * math.sin(3 * phase)) + 400 * filtered
        result.append(max(-32768, min(32767, round(value))))
    return result


class Codec:
    def __init__(self):
        library = ctypes.util.find_library('gsm')
        if not library:
            raise RuntimeError('libgsm runtime missing: install libgsm1 (Debian/Ubuntu) or libgsm (Homebrew)')
        self.lib = ctypes.CDLL(library)
        self.lib.gsm_create.argtypes = []
        self.lib.gsm_create.restype = ctypes.c_void_p
        self.lib.gsm_destroy.argtypes = [ctypes.c_void_p]
        self.lib.gsm_destroy.restype = None
        self.signal = ctypes.c_int16 * 160
        self.frame = ctypes.c_ubyte * 33
        self.lib.gsm_encode.argtypes = [ctypes.c_void_p, self.signal, self.frame]
        self.lib.gsm_encode.restype = None
        self.lib.gsm_decode.argtypes = [ctypes.c_void_p, self.frame, self.signal]
        self.lib.gsm_decode.restype = ctypes.c_int

    def encode_decode(self, samples):
        encoder, decoder = self.lib.gsm_create(), self.lib.gsm_create()
        if not encoder or not decoder:
            if encoder:
                self.lib.gsm_destroy(encoder)
            if decoder:
                self.lib.gsm_destroy(decoder)
            raise RuntimeError('libgsm allocation failed')
        frames, decoded = bytearray(), []
        try:
            for offset in range(0, len(samples), 160):
                block = samples[offset:offset+160]
                if len(block) != 160:
                    raise ValueError('partial GSM-FR input frame')
                frame, output = self.frame(), self.signal()
                self.lib.gsm_encode(encoder, self.signal(*block), frame)
                if frame[0] >> 4 != 0xd or self.lib.gsm_decode(decoder, frame, output) != 0:
                    raise RuntimeError('libgsm failed to produce/decode a full-rate frame')
                frames.extend(frame)
                decoded.extend(output)
        finally:
            self.lib.gsm_destroy(encoder)
            self.lib.gsm_destroy(decoder)
        return bytes(frames), decoded


def render_assets(seconds=DEFAULT_SECONDS):
    codec = Codec()
    rich = waveform(seconds)
    frames, decoded = codec.encode_decode(rich)
    downlink, downlink_decoded = codec.encode_decode(waveform(seconds, 440))
    return {
        'fish.fr': frames,
        'fish_dec.wav': wav_bytes(decoded),
        'fish_8k.s16': pcm_bytes(rich),
        'fish_8k.wav': wav_bytes(rich),
        'accept_dl.fr': downlink,
        'accept_dl.s16': pcm_bytes(downlink_decoded),
        'accept_ul.s16': pcm_bytes(waveform(seconds, 660)),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--seconds', type=int, default=DEFAULT_SECONDS)
    args = parser.parse_args()
    if args.out.exists() or args.out.is_symlink():
        parser.error('output must be a new directory; existing/private fixtures are never overwritten')
    try:
        assets = render_assets(args.seconds)
    except (ValueError, OSError, RuntimeError) as error:
        parser.exit(1, str(error)+'\n')
    args.out.mkdir(parents=True, mode=0o700)
    for name, data in assets.items():
        (args.out/name).write_bytes(data)
    metadata = dict(recipe=1, seconds=args.seconds, rate=RATE, frames=args.seconds*50,
        generator_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        source='Procedural harmonic/envelope/noise signal and 440/660 Hz tones; no recordings or external vectors',
        license='GPL-2.0', files={name:hashlib.sha256(data).hexdigest() for name, data in assets.items()})
    (args.out/'provenance.json').write_text(json.dumps(metadata, indent=2)+'\n')
    (args.out/'README.md').write_text('''# Generated diagnostic audio

These signals contain no speech/music recordings, external conformance vectors
or handset data. `fish` is a historical filename; its public contents are a
synthetic changing-pitch/envelope/noise signal. `accept_dl` is GSM-FR-encoded
440 Hz with its independently decoded PCM reference. `accept_ul` is 660 Hz PCM.
All PCM is mono signed 16-bit little-endian at 8 kHz. FR frames are 33 bytes
each; there are 50 frames per second.

Generated by `tools/generate_test_audio.py` using the system libgsm runtime.
See provenance.json for duration, recipe/source identity and exact hashes.
Data is provided under the project's GPLv2 terms. The encoder library is not
bundled. To regenerate, use a NEW output directory and the recorded duration.
Original private recordings and Seq01 conformance material are not exported.

These fixtures test media transport, codec interfaces and playback timing.
They do not prove subjective speech quality, conformance against proprietary
test vectors or realtime performance with every possible audio input.
''')
    print(json.dumps(dict(out=str(args.out), files=len(assets), seconds=args.seconds)))


if __name__ == '__main__':
    main()
