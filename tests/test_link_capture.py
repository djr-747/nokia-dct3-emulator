"""Independent raw capture vectors: never certify a broken media trace."""
import importlib.util
from pathlib import Path
import struct
import tempfile
import unittest

spec=importlib.util.spec_from_file_location('check_link_capture',Path(__file__).resolve().parents[1]/'tools/check_link_capture.py')
capture=importlib.util.module_from_spec(spec);spec.loader.exec_module(capture)


def packet(sequence,stage=1,kind=1,change=False):
    payload=bytes([0xd0,1 if change else 0])+bytes(31) if kind==1 else b''
    wire=struct.pack('>BBBBI16sQII',1,kind,0 if stage==1 else 1,len(payload),
                     7,b'A'*16,5,sequence,sequence*160)+payload
    return struct.pack('<QBB6x33s33s73s5x',1000+sequence,stage,len(wire),b'700005',b'700001',wire)


def trace(records,*,limited=0,failed=0,footer=True):
    data=capture.HEADER+b''.join(records)
    if footer:
        tail=bytearray(160);tail[8]=255
        struct.pack_into('<QQQQ',tail,16,len(records),0,limited,failed)
        data+=tail
    return data


class CaptureTests(unittest.TestCase):
    def check(self,data):
        with tempfile.TemporaryDirectory() as root:
            p=Path(root)/'trace.lcap';p.write_bytes(data)
            return capture.inspect(p)[0]

    def test_exact_speech_and_payloadless_sid_preserve_both_boundaries(self):
        report=self.check(trace([packet(1),packet(1,2),packet(2,kind=2),packet(2,2,2)]))
        self.assertTrue(report['ok']);self.assertEqual(report['flows'][0]['matched'],2)
        self.assertEqual(report['flows'][0]['kinds'],dict(speech=1,sid=1))

    def test_changes_missing_handoffs_and_explicit_drops_are_not_a_pass(self):
        for end in ([],[packet(1,2,change=True)],[packet(1,3)]):
            with self.subTest(end=end):self.assertFalse(self.check(trace([packet(1),*end]))['ok'])

    def test_missing_footer_limit_or_write_failure_never_claim_complete(self):
        for fields in (dict(footer=False),dict(limited=1),dict(failed=1)):
            with self.subTest(fields=fields):
                report=self.check(trace([packet(1),packet(1,2)],**fields))
                self.assertFalse(report['ok']);self.assertFalse(report['complete'])
                self.assertTrue(report['relay_forwarding_exact'])

    def test_reordering_and_duplicate_are_distinct_from_true_sequence_loss(self):
        for order,missing,reordered,duplicates in (([1,3,2,4],0,1,0),([1,3],1,0,0),([1,1,2],0,0,1)):
            rows=[]
            for seq in order:rows.extend([packet(seq),packet(seq,2)])
            report=self.check(trace(rows));f=report['flows'][0]
            self.assertEqual((f['sequence_gaps'],f['reordered_ingress'],f['duplicate_ingress']),
                             (missing,reordered,duplicates))
            self.assertTrue(report['relay_forwarding_exact']);self.assertFalse(report['stream_clean'])

    def test_short_or_forged_footer_rejected(self):
        good=trace([packet(1),packet(1,2)])
        for data in (good[:-1],good+b'X',good[:16]+good[-160:]):
            with self.subTest(size=len(data)),self.assertRaises(ValueError):self.check(data)


if __name__=='__main__':unittest.main()
