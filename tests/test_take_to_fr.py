#!/usr/bin/env python3
"""Shared microphone/fill resampling, with no handset or network state."""
import math
import ctypes
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import take_to_fr as fill


class FillResampling(unittest.TestCase):
    def test_existing_8k_pcm_is_unchanged(self):
        source=[-32768,-12345,-1,0,1,12345,32767]
        self.assertIs(fill.resample_8k(source,8000),source)

    def test_native_direct_path_preserves_signed_endpoints(self):
        source=[-32768,-12345,-1,0,1,12345,32767]
        raw=struct.pack('<7h',*source)
        result=subprocess.run([str(ROOT/'build/dct3_pcm_resample'),'8000','7'],
                              input=raw,capture_output=True,check=True,timeout=5)
        self.assertEqual(result.stdout,raw)

    def test_counts_and_tail_flush(self):
        for rate in (4000,16000,32000,44100,48000,96000,192000,384000):
            with self.subTest(rate=rate):
                result=fill.resample_8k([12345]*10003,rate)
                self.assertEqual(len(result),10003*8000//rate)
                self.assertTrue(all(-32768<=value<=32767 for value in result))

    def test_short_and_empty_inputs(self):
        self.assertEqual(fill.resample_8k([],48000),[])
        self.assertEqual(len(fill.resample_8k([12345]*37,48000)),6)

    def test_alias_rejection_and_voice_band(self):
        for rate in (32000,44100,48000):
            for hz,target,minimum,maximum in ((1000,1000,.99,1.01),
                                             (3400,3400,.94,1.02),
                                             (6000,2000,0,.001)):
                with self.subTest(rate=rate,hz=hz):
                    source=[round(10000*math.sin(2*math.pi*hz*i/rate)) for i in range(rate)]
                    result=fill.resample_8k(source,rate)[160:-160]
                    re=sum(v*math.cos(2*math.pi*target*i/8000) for i,v in enumerate(result))
                    im=sum(v*math.sin(2*math.pi*target*i/8000) for i,v in enumerate(result))
                    gain=2*math.hypot(re,im)/len(result)/10000
                    self.assertGreaterEqual(gain,minimum)
                    self.assertLess(gain,maximum)

    def test_dc_gain(self):
        result=fill.resample_8k([12345]*48000,48000)
        self.assertEqual(result[160:-160],[12345]*(8000-320))

    def test_malformed_native_input_fails(self):
        for rate,count,raw in (('0','1',b'\0\0'),('48000','1',b'\0'),
                               ('48000','2',b'\0\0'),('48000','1',b'\0'*4)):
            with self.subTest(rate=rate,count=count,raw=raw):
                result=subprocess.run([str(ROOT/'build/dct3_pcm_resample'),rate,count],
                                      input=raw,capture_output=True,timeout=5)
                self.assertNotEqual(result.returncode,0)

    def test_invalid_rate(self):
        for rate in (-1,0,999,384001):
            with self.subTest(rate=rate):
                with self.assertRaises(ValueError): fill.resample_8k([1]*160,rate)

    def test_real_fill_encoding_preserves_voice_and_rejects_folded_tone(self):
        for hz in (0,1000,6000):
            with self.subTest(hz=hz),tempfile.TemporaryDirectory() as directory:
                source=Path(directory)/'source.s16'
                dest=Path(directory)/'encoded.fr'
                values=[round(10000*math.sin(2*math.pi*hz*i/48000)) for i in range(48000)]
                source.write_bytes(struct.pack('<48000h',*values))
                subprocess.run([sys.executable,str(ROOT/'tools/take_to_fr.py'),str(source),
                                '--rate','48000','--out',str(dest)],check=True,
                               capture_output=True,timeout=10)
                frames=dest.read_bytes()
                self.assertEqual(len(frames),50*33)
                lib=fill.load_gsm()
                in_type=ctypes.c_ubyte*33
                out_type=ctypes.c_int16*160
                lib.gsm_decode.argtypes=[ctypes.c_void_p,ctypes.POINTER(in_type),ctypes.POINTER(out_type)]
                lib.gsm_decode.restype=ctypes.c_int
                handle=lib.gsm_create()
                self.assertTrue(handle)
                decoded=[]
                try:
                    for at in range(0,len(frames),33):
                        encoded=in_type.from_buffer_copy(frames[at:at+33])
                        output=out_type()
                        self.assertEqual(lib.gsm_decode(handle,encoded,output),0)
                        decoded.extend(output)
                finally:
                    lib.gsm_destroy(handle)
                middle=decoded[1600:-1600]
                mean=sum(middle)/len(middle)
                ac_rms=math.sqrt(sum((v-mean)**2 for v in middle)/len(middle))
                re=sum(v*math.cos(2*math.pi*2000*i/8000) for i,v in enumerate(middle))
                im=sum(v*math.sin(2*math.pi*2000*i/8000) for i,v in enumerate(middle))
                folded_amplitude=2*math.hypot(re,im)/len(middle)
                print(f'fill tone={hz} mean={mean:.4f} ac_rms={ac_rms:.4f} folded2k={folded_amplitude:.4f}')
                if hz==1000:
                    self.assertGreater(ac_rms,4000)
                else:
                    # GSM-FR can retain a tiny DC floor even for encoded
                    # zero input. Test the unwanted AC/folded tone, with
                    # that zero-source control, rather than removing it.
                    self.assertLess(ac_rms,10)
                    self.assertLess(folded_amplitude,10)


if __name__=='__main__':
    unittest.main()
