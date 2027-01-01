"""Offline DSP extraction uses only the saved API data window."""
import io
import struct
import unittest

from tools.dsp import disasm_dump as disasm


def native_image():
    # Pin the capture layout independently of the parser. The other
    # sections need framing only, since this tool never restores them.
    dsp = bytearray(177805)
    struct.pack_into("<8sII", dsp, 0, b"D54SNAP\0", 79, 42112)
    # The 16-byte header, 42112-byte context and 101-byte TxImage
    # precede a DeviceImage with data at byte 404.
    data = 16 + 42112 + 101 + 404
    struct.pack_into("<HH", dsp, data + 2 * 0x0800, 0x1234, 0x5678)
    struct.pack_into("<H", dsp, data + 2 * 0x1fff, 0xabcd)
    return [(b"ARM", 1, b"A"), (b"MAD2", 17, b"M"), (b"COBBA", 38, b"C"),
            (b"DSP", 1, dsp), (b"SIM", 2, b"S"), (b"RAM", 1, b"R")]


def image(sections, *, flags=0, version=24):
    raw = struct.pack("<8sIIIQQ", b"DCT3MACH", version, len(sections), flags, 16000000, 0)
    return raw + b"".join(struct.pack("<8sII", tag, ver, len(buf)) + buf
                          for tag, ver, buf in sections)


class HeadersOnly(io.BytesIO):
    def read(self, size=-1):
        if not 0 <= size <= 36:
            raise AssertionError(f"unexpected bulk read of {size} bytes")
        return super().read(size)


class TestOverlay(unittest.TestCase):
    def setUp(self):
        self.sections = native_image()

    def test_legacy_word_order_and_range(self):
        for name, start in [("api", 0x800), ("prog", 0), ("data", 0)]:
            dump = io.BytesIO(b"\x12\x34\x56\x78")
            self.assertEqual(disasm.dump_words(dump, name, start + 1, 1), b"\x78\x56")
            with self.assertRaises(ValueError):
                disasm.dump_words(dump, name, start - 1, 1)
            with self.assertRaises(ValueError):
                disasm.dump_words(dump, name, start, 3)

    def test_little_endian_words_and_boundaries(self):
        blob = HeadersOnly(image(self.sections))
        self.assertEqual(disasm.snapshot_api(blob, 0x800, 2), b"\x34\x12\x78\x56")
        self.assertEqual(disasm.snapshot_api(blob, 0x1fff, 1), b"\xcd\xab")

    def test_mapped_boot_and_optional_sections_in_another_order(self):
        parts = [(b"REPLAY", 1, b"K"), *reversed(self.sections), (b"PEER", 1, b"P")]
        blob = HeadersOnly(image(parts, flags=0x80000001))
        self.assertEqual(disasm.snapshot_api(blob, 0x801, 1), b"\x78\x56")

    def test_read_only_the_common_overlay(self):
        for addr, size in [(0x7ff, 2), (0x800, 0), (0x900, -1), (0x1fff, 2),
                           (0x2000, 1), (0x800, 2**40)]:
            with self.subTest(addr=addr, size=size), self.assertRaises(ValueError):
                disasm.snapshot_api(io.BytesIO(image(self.sections)), addr, size)

    def test_reject_bad_envelope_before_showing_words(self):
        parts = self.sections
        good = image(parts)
        for i, raw in enumerate((
            b"", b"BADMAGIC" + good[8:], image(parts, version=23),
            image(parts, flags=2), good[:40], good[:-1], good + b"!",
            image(parts[1:]), image(parts + [parts[3]]),
            image(parts + [(b"OTHER", 1, b"x")]),
            image(parts[1:] + [(b"PEER", 1, b"P")]),
            good[:48] + b"\xff" * 4 + good[52:],
        )):
            with self.subTest(case=i), self.assertRaises(ValueError):
                disasm.snapshot_api(io.BytesIO(raw), 0x800, 1)

    def test_reject_unknown_dsp_layouts(self):
        _, _, dsp = self.sections[3]
        for i, section in enumerate((
            (b"DSP", 2, dsp),
            (b"DSP", 1, b"HLE"),
            (b"DSP", 1, dsp[:-1]),
            (b"DSP", 1, b"INVALID!" + dsp[8:]),
            (b"DSP", 1, dsp[:8] + struct.pack("<I", 78) + dsp[12:]),
            (b"DSP", 1, dsp[:12] + struct.pack("<I", 42111) + dsp[16:]),
        )):
            with self.subTest(case=i), self.assertRaises(ValueError):
                parts = self.sections.copy()
                parts[3] = section
                disasm.snapshot_api(io.BytesIO(image(parts)), 0x800, 1)
