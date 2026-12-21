import importlib.util
import io
import re
from pathlib import Path
import struct
import tempfile
import unittest
import wave

spec = importlib.util.spec_from_file_location('generate_test_audio',
    Path(__file__).resolve().parents[1]/'tools/generate_test_audio.py')
audio = importlib.util.module_from_spec(spec)
spec.loader.exec_module(audio)
ear_spec = importlib.util.spec_from_file_location('check_5110_earpiece',
    Path(__file__).resolve().parents[1]/'tools/guards/check_5110_earpiece.py')
ear = importlib.util.module_from_spec(ear_spec)
ear_spec.loader.exec_module(ear)


class GeneratedAudioTests(unittest.TestCase):
    def test_earpiece_finds_low_pitch_and_rejects_a_matching_prefix(self):
        # A 4 ms excerpt of a 180 Hz tone cannot cross zero four times.
        reference = audio.waveform(4, 180)
        excerpt = reference[123:16123]
        with tempfile.TemporaryDirectory() as directory:
            clip = Path(directory)/'ear.pcm'
            clip.write_bytes(audio.pcm_bytes(excerpt))
            self.assertTrue(ear.contains_speech(clip, reference))
            clip.write_bytes(audio.pcm_bytes(excerpt[:96] + audio.waveform(4, 660)[96:16000]))
            self.assertFalse(ear.contains_speech(clip, reference))

    def test_embedded_fallback_is_generated_without_a_recording(self):
        source = (Path(__file__).resolve().parents[1]/'src/host/tch_audio_fixture.c').read_text()
        initializer = re.search(r's_generated_fallback\[[^]]+\]\s*=\s*\{([^}]+)\}', source)
        self.assertIsNotNone(initializer)
        embedded = bytes(int(value, 16) for value in
                         re.findall(r'0x([0-9a-fA-F]{2})\b', initializer.group(1)))
        frames, _ = audio.Codec().encode_decode(audio.waveform(4)[:160])
        self.assertEqual(len(embedded), 33)
        self.assertEqual(embedded, frames)

    def test_waveforms_are_bounded_and_nonstationary(self):
        samples = audio.waveform(4)
        self.assertEqual(len(samples), 32000)
        self.assertGreater(max(samples), 4000)
        self.assertLess(max(abs(x) for x in samples), 16000)
        self.assertNotEqual(samples[:160], samples[160:320])
        self.assertEqual(samples, audio.waveform(4))

    def test_codec_frames_and_decoded_reference_have_the_same_timeline(self):
        assets = audio.render_assets(4)
        self.assertEqual(set(assets), set(audio.ASSETS))
        self.assertEqual(len(assets['fish.fr']), 200*33)
        self.assertTrue(all(assets['fish.fr'][i] >> 4 == 0xd for i in range(0, 200*33, 33)))
        self.assertEqual(len(assets['accept_dl.s16']), 32000*2)
        with wave.open(io.BytesIO(assets['fish_dec.wav']), 'rb') as data:
            self.assertEqual((data.getnchannels(), data.getsampwidth(), data.getframerate(), data.getnframes()),
                             (1, 2, 8000, 32000))

    def test_uplink_has_required_660_hz_energy(self):
        import math
        samples = struct.unpack('<32000h', audio.pcm_bytes(audio.waveform(4, 660)))
        a = sum(x*math.cos(2*math.pi*660*n/8000) for n, x in enumerate(samples))
        b = sum(x*math.sin(2*math.pi*660*n/8000) for n, x in enumerate(samples))
        self.assertGreater(2*math.hypot(a,b)/len(samples), 11999)


if __name__ == '__main__':
    unittest.main()
