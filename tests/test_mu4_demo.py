"""Check the demo FAT volume without requiring any handset in the test runner."""
import hashlib
import os
from pathlib import Path
import struct
import sys
import tempfile
import unittest
import wave
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/dsp"))
import extract_5510_mu4 as mu4
import mu4_provision as setup
import mu4_demo as demo
import mu4_music as music
from extract_5510_mu4 import DESTINATION, FACTORY_HASHES


class Mu4DemoTests(unittest.TestCase):
    def test_multi_sector_chains_and_directory(self):
        releases = [DESTINATION / name / "FactoryNAND.pages.bin" for name in FACTORY_HASHES]
        if not any(p.is_file() for p in releases):
            self.skipTest("local service images unavailable")
        # Cross packed entry 341 (byte 511) and a root directory page.
        tracks = [(f"SONG{i:04d}".encode(), bytes([i + 1]) * n)
                  for i, n in enumerate([339 * 16384, 32769] + [173] * 15)]
        for release in releases:
            if not release.is_file():
                continue
            with self.subTest(release=release):
                factory = release.read_bytes()
                images = dict(demo.RECORD.iter_unpack(demo.seed_tracks(factory, tracks)))
                fat = b"".join(images[n][:512] for n in (34, 35))
                self.assertEqual(fat, b"".join(images[n][:512] for n in (161, 162)))
                seen = set()
                for i, (name, track) in enumerate(tracks):
                    first = i % 16 * 32
                    entry = images[288 + i // 16][first:first + 32]
                    self.assertEqual(entry[:11], name + b"LSE")
                    cluster, size = struct.unpack_from("<HI", entry, 26)
                    self.assertEqual(size, len(track))
                    read = bytearray()
                    while cluster != 0xfff:
                        self.assertNotIn(cluster, seen)
                        seen.add(cluster)
                        page = 320 + (cluster - 2) * 32
                        for j in range(32):
                            if len(read) < size:
                                read += images[page + j][:512]
                        off = cluster * 3 // 2
                        pair = int.from_bytes(fat[off:off + 2], "little")
                        cluster = (pair >> (4 if cluster & 1 else 0)) & 0xfff
                    self.assertEqual(read[:size], track)
                self.assertIn(341, seen)
                with self.assertRaises(ValueError):
                    demo.seed_tracks(factory, [tracks[0], tracks[0]])

    def test_audio_import(self):
        try:
            lib = music.open_library()
            music.ct.CDLL("libmp3lame.so.0")
        except (ValueError, OSError):
            self.skipTest("optional audio libraries unavailable")
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "Artist - Song.wav"
            with wave.open(str(source), "wb") as wav:
                wav.setparams((1, 2, 22050, 0, "NONE", ""))
                wav.writeframes(b"\x00\x08\x00\xf8" * 11025)
            encoded = music.read_track(lib, source)
            self.assertIn(b"Song", encoded[:384])
            self.assertIn(b"Artist", encoded[:384])
            self.assertIn(b"1000", encoded[:384])
            self.assertEqual(encoded[384:403], b"LockStream Embedded")
            self.assertEqual(encoded[896:898], b"\xff\xfb")
            self.assertEqual(encoded[898] & 0xfc, 0x90)  # MPEG-1 Layer III, 128 kb/s, 44.1 kHz
            self.assertGreater(len(encoded), 16000)
            with self.assertRaises(FileExistsError):
                demo.save_new(source, encoded)
            self.assertEqual(source.read_bytes()[:4], b"RIFF")
            with self.assertRaises(ValueError):
                music.create_music(Path(tmp), source, [source])
            with self.assertRaises(ValueError):
                music.read_track(lib, Path(tmp) / "missing.wav")
            empty = Path(tmp) / "empty.wav"
            with wave.open(str(empty), "wb") as wav:
                wav.setparams((2, 2, 44100, 0, "NONE", ""))
            with self.assertRaises(ValueError):
                music.read_track(lib, empty)

    def test_wrapper_preserves_audio(self):
        with patch.object(demo, "stereo_mp3", return_value=b"audio"):
            track = demo.demo_track()
        self.assertTrue(track.startswith(b"ID3\x03"))
        self.assertIn(b"Stereo Test", track[:384])
        self.assertEqual(track[384:403], b"LockStream Embedded")
        self.assertEqual(track[896:], b"audio")

    def test_seeding_does_not_overwrite_files(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            save = root / "stereo-demo.pages.bin"
            save.write_bytes(b"previous session")
            demo.create_demo(root, save)
            self.assertEqual(save.read_bytes(), b"previous session")
            alias = root / "alias"
            alias.symlink_to(save)
            with self.assertRaises(ValueError):
                demo.create_demo(root, alias)

    def test_rejects_non_factory_input(self):
        with self.assertRaises(ValueError):
            demo.seed_image(b"existing user NAND", b"music")

    def test_visible_volume(self):
        installed = [name for name in FACTORY_HASHES
                     if (DESTINATION / name / "FactoryNAND.pages.bin").is_file()]
        if not installed:
            self.skipTest("local service images unavailable")
        track = bytes(range(251)) * 101
        for release in installed:
            with self.subTest(release=release):
                source = DESTINATION / release / "FactoryNAND.pages.bin"
                original = source.read_bytes()
                image = demo.seed_image(original, track)
                self.assertEqual(hashlib.sha256(source.read_bytes()).hexdigest(),
                                 FACTORY_HASHES[release])
                before = dict(demo.RECORD.iter_unpack(original))
                after = dict(demo.RECORD.iter_unpack(image))
                boot = 1 + struct.unpack_from("<I", before[1], 454)[0]
                first = boot + struct.unpack_from("<H", before[boot], 14)[0]
                sectors = struct.unpack_from("<H", before[boot], 22)[0]
                root = first + 2 * sectors
                first_data = root + struct.unpack_from("<H", before[boot], 17)[0] // 16
                self.assertEqual(after[root][:11], b"TUNETESTLSE")
                self.assertEqual(struct.unpack_from("<HI", after[root], 26), (2, len(track)))
                for fat in (first, first + sectors):
                    # Packed FAT12 entries 2 -> 3 -> end, in both tables.
                    self.assertEqual(after[fat][:6], b"\xff\xff\xff\x03\xf0\xff")
                    self.assertEqual(after[fat][6:], before[fat][6:])
                longer = dict(demo.RECORD.iter_unpack(demo.seed_image(original, track * 3)))
                for fat in (first, first + sectors):
                    # 2 -> 3 -> 4 -> 5 -> 6 -> end. Cluster 7 remains free.
                    self.assertEqual(longer[fat][3:12], bytes.fromhex("03 40 00 05 60 00 ff 0f 00"))
                recovered = b"".join(after[first_data + i][:512]
                                     for i in range((len(track) + 511) // 512))
                self.assertEqual(recovered[:len(track)], track)
                for number, page in before.items():
                    self.assertEqual(after[number][512:], page[512:])
                    if number not in (first, first + sectors, root) and not (
                            first_data <= number < first_data + len(recovered) // 512):
                        self.assertEqual(after[number], page)


class MusicSetupTests(unittest.TestCase):
    def test_stock_file_manifest(self):
        keys = {mu4.INITDISK, "initdisk_R060.a00", "U301_MSP430.bin", "maskrom.bin"}
        for revision in ("R060", "R061"):
            keys.add(f"InitData_{revision}.a00")
            keys.update(f"{revision}/{name}" for name in
                        ("InitData.bin", *mu4.SECTION_FILES.values(), mu4.FACTORY))
        self.assertEqual(set(mu4.HASHES), keys)
        for key, row in mu4.HASHES.items():
            with self.subTest(key=key):
                self.assertGreater(row["bytes"], 0)
                self.assertRegex(row["sha1"], "^[0-9a-f]{40}$")
                self.assertRegex(row["sha256"], "^[0-9a-f]{64}$")

    def test_optional_rom_fingerprints(self):
        # Both frontends must identify the same ROMs as the export audit.
        native = (mu4.ROOT / "src/models/5510/mu4.h").read_text()
        web = (mu4.ROOT / "web/mu4.js").read_text()
        for name, size in (("U301_MSP430.bin", 16384), ("maskrom.bin", 32768)):
            with self.subTest(name=name):
                image = mu4.HASHES[name]
                self.assertEqual(image["bytes"], size)
                self.assertIn(image["sha1"], native)
                self.assertIn(image["sha256"], web)

    def test_optional_rom_lookup(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            rev = root / "R060"
            rev.mkdir()
            self.assertEqual(list(setup.optional_images(rev)), [])
            mcu, mask = "U301_MSP430.bin", "maskrom.bin"
            (root / mcu).touch()
            (root / mask).touch()
            self.assertEqual(dict(setup.optional_images(rev)), {root / mcu: mcu, root / mask: mask})
            (rev / mcu).touch()
            self.assertEqual(dict(setup.optional_images(rev)), {rev / mcu: mcu, root / mask: mask})
            custom = root / "custom"
            custom.mkdir()
            self.assertEqual(list(setup.optional_images(custom)), [])

    def test_each_digest_matters_before_install(self):
        blob = b"installation test"
        row = dict(bytes=len(blob), sha1=hashlib.sha1(blob).hexdigest(),
                   sha256=hashlib.sha256(blob).hexdigest())
        with tempfile.TemporaryDirectory() as tmp, patch.dict(mu4.HASHES, {"first": row}):
            root = Path(tmp)
            for key, invalid in (("bytes", 0), ("sha1", "0"*40), ("sha256", "0"*64)):
                with self.subTest(key=key), patch.dict(mu4.HASHES, {"second": dict(row, **{key: invalid})}):
                    with self.assertRaisesRegex(ValueError, "second"):
                        mu4.install_images(root, {"first": blob, "second": blob})
                    self.assertEqual(list(root.iterdir()), [])
            mu4.install_images(root, {"first": blob})
            (root / "first").write_bytes(b"x" * len(blob))
            with self.assertRaises(ValueError):
                mu4.install_images(root, {"first": blob})
            self.assertEqual((root / "first").read_bytes(), b"x" * len(blob))

    def test_bundled_tracks(self):
        self.assertEqual(len(setup.SONGS), 4)
        for i, (name, track) in enumerate(setup.tracks(), 1):
            filename, title, artist, ms, _ = setup.SONGS[i - 1]
            with self.subTest(name=name):
                self.assertEqual(name, f"SONG{i:04d}".encode())
                for value in (title, artist, str(ms)):
                    self.assertIn(value.encode(), track[:384])
                self.assertEqual(track[384:403], b"LockStream Embedded")
                self.assertEqual(track[896:898], b"\xff\xfb")
                self.assertEqual(track[896:], (setup.ASSETS / filename).read_bytes())
        with tempfile.TemporaryDirectory() as tmp, patch.object(setup, "ASSETS", Path(tmp)):
            (Path(tmp) / setup.SONGS[0][0]).write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "audio verification"):
                next(setup.tracks())

    def test_missing_firmware_and_verify_do_not_write(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for verify in (True, False):
                with self.assertRaisesRegex(ValueError, "InitData_R061.a00"):
                    setup.service_images(root / "R061", "R061", verify=verify)
            self.assertEqual(list(root.iterdir()), [])

    def test_new_library_and_existing_saves(self):
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, {"XDG_STATE_HOME": tmp}):
            folder = Path(tmp) / "service" / "R061"
            with patch.object(setup, "seed_tracks", return_value=b"new playlist") as seed:
                path = setup.provision(folder, b"factory", "library")
                self.assertEqual(path, Path(tmp) / "nokia-dct3-emu/5510/R061/music-nand.pages.bin")
                self.assertEqual(path.read_bytes(), b"new playlist")
                path.write_bytes(b"personal music")
                self.assertEqual(path, setup.provision(folder, b"factory", "library"))
                self.assertEqual(seed.call_count, 1)
                mix = setup.provision(folder, b"factory", "mix")
                self.assertEqual(mix.read_bytes(), b"new playlist")
                self.assertNotEqual(mix, setup.state_path(folder, "demo"))
                self.assertNotEqual(path, setup.state_path(folder.with_name("R060"), "library"))
                self.assertEqual(path.read_bytes(), b"personal music")
                mix.unlink()
                mix.symlink_to(path)
                with self.assertRaises(ValueError):
                    setup.provision(folder, b"factory", "mix")
                self.assertEqual(path.read_bytes(), b"personal music")
                mix.unlink()
                mix.touch()
                with self.assertRaises(ValueError):
                    setup.provision(folder, b"factory", "mix")
                self.assertEqual(mix.stat().st_size, 0)

    def test_local_music_firmware_and_first_boot(self):
        expected = {
            "R060": "29bb5e1e18c83cebbceeea1cd9ebe7bf68c857b4a1adaca2835b0a736c2605ec",
            "R061": "37746360663d02572acba2e0bd5006a86d172e2f2b9b0cd37116bf62269393aa",
        }
        for revision in expected:
            folder = DESTINATION / revision
            if not all((folder / name).is_file() for name in (mu4.FACTORY, "ResidentBoot.bin")):
                continue
            with self.subTest(revision=revision), tempfile.TemporaryDirectory() as tmp:
                seed = setup.service_images(folder, revision, verify=True)
                image = demo.seed_tracks(seed, setup.tracks())
                self.assertEqual(hashlib.sha256(image).hexdigest(), expected[revision])
                custom = Path(tmp) / "my board"
                custom.mkdir()
                (custom / mu4.FACTORY).write_bytes(seed)
                (custom / "ResidentBoot.bin").write_bytes((folder / "ResidentBoot.bin").read_bytes())
                self.assertEqual(setup.detect_revision(custom), revision)
                self.assertEqual(setup.service_images(custom, revision, verify=True), seed)
                name = f"{revision}/{mu4.FACTORY}"
                with patch.dict(mu4.HASHES, {name: dict(mu4.HASHES[name], sha1="0"*40)}):
                    with self.assertRaises(ValueError):
                        demo.seed_tracks(seed, setup.tracks())
                with self.assertRaises(ValueError):
                    setup.service_images(custom, "R060" if revision == "R061" else "R061")
                if (folder / "InitData.bin").is_file():
                    stream = (folder / "InitData.bin").read_bytes()
                    self.assertEqual(mu4.pack_initdata(mu4.unpack_initdata(stream), revision), stream)


if __name__ == "__main__":
    unittest.main()
