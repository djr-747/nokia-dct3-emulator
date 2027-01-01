#!/usr/bin/env python3
"""An optimized GUI must never outlive the source/binary it was validated on."""
import importlib.util
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/perf"))
from test_perf_pgo_qualification import valid as qualified_fixture,valid_shared

spec = importlib.util.spec_from_file_location(
    "gui_binary", Path(__file__).resolve().parents[1] / "tools/perf/gui_binary.py")
gui = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gui)


class SelectionTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        (self.root / "src").mkdir()
        (self.root / "src/core.c").write_text("original source\n")
        (self.root / "Makefile").write_text("original flags\n")
        for name in gui.QUALIFICATION_FILES:
            path=self.root/name
            path.parent.mkdir(parents=True,exist_ok=True)
            path.write_text('validator fixture\n')
        normal = self.root / gui.NORMAL
        normal.parent.mkdir(parents=True)
        normal.write_bytes(b"normal lean executable")
        sdk = self.root / "build/sysroot-openssl/usr/lib/x86_64-linux-gnu/libcrypto.so.3"
        sdk.parent.mkdir(parents=True)
        sdk.write_bytes(b"pinned SDK library fixture")
        self.binary = self.root / "candidate"
        self.binary.write_bytes(b"validated executable")
        self.binary.chmod(0o755)
        self.proof = self.root / "proof.json"
        self.record()

    def record(self):
        self.proof.write_text(json.dumps(dict(qualified_fixture(), **{
            "inputs": gui.inputs(self.root),
            "binary_sha256": gui.digest(self.binary),
            "normal_binary_sha256": gui.digest(self.root / gui.NORMAL),
            "qualification_inputs":gui.qualification_inputs(self.root),
        })))

    def publish(self):
        gui.publish(self.root, self.binary, self.proof)

    def test_system_crypto_needs_no_private_sdk_and_updates_invalidate_selection(self):
        with tempfile.TemporaryDirectory() as directory:
            external = Path(directory)
            header = external/'include/openssl/crypto.h'
            library = external/'lib/libcrypto.so'
            for path in (header, library):
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(b'qualified system dependency')
            metadata = dict(mode='system', include=str(external/'include'), library=str(external/'lib'))
            shutil.rmtree(self.root/'build/sysroot-openssl')
            with patch.object(gui, 'crypto_info', return_value=metadata):
                self.record(); self.publish()
                self.assertFalse((self.root/gui.OPTIMIZED.parent/'sysroot-openssl').exists())
                self.assertEqual(gui.select(self.root), gui.OPTIMIZED)
                for path in (header, library):
                    path.write_bytes(b'updated dependency')
                    self.assertEqual(gui.select(self.root), gui.NORMAL)
                    with self.assertRaises(ValueError): self.publish()
                    path.write_bytes(b'qualified system dependency')
                    self.assertEqual(gui.select(self.root), gui.OPTIMIZED)
                library.unlink()
                self.assertEqual(gui.select(self.root), gui.NORMAL)

    def test_missing_and_valid(self):
        self.assertEqual(gui.select(self.root), gui.NORMAL)
        self.publish()
        self.assertEqual(gui.select(self.root), gui.OPTIMIZED)

    def test_published_sdk_link_survives_checkout_relocation(self):
        self.publish()
        with tempfile.TemporaryDirectory() as destination:
            relocated = Path(destination) / "checkout"
            shutil.copytree(self.root, relocated, symlinks=True)
            link = relocated / gui.OPTIMIZED.parent / "sysroot-openssl"
            self.assertFalse(Path(os.readlink(link)).is_absolute())
            self.assertEqual(link.resolve(), (relocated / "build/sysroot-openssl").resolve())
            self.assertEqual(gui.select(relocated), gui.OPTIMIZED)

    def test_missing_or_redirected_sdk_link_is_not_selected_or_overwritten(self):
        self.publish()
        link = self.root / gui.OPTIMIZED.parent / "sysroot-openssl"
        link.unlink()
        self.assertEqual(gui.select(self.root), gui.NORMAL)
        gui.bind_sdk(self.root, link.parent)
        self.assertEqual(gui.select(self.root), gui.OPTIMIZED)
        link.unlink()
        link.symlink_to(self.root / "another-sdk", target_is_directory=True)
        self.assertEqual(gui.select(self.root), gui.NORMAL)
        with self.assertRaises(ValueError): self.publish()
        self.assertEqual(os.readlink(link), str(self.root / "another-sdk"))

    def test_changed_qualification_tools_invalidate_a_selected_build(self):
        self.publish()
        path=self.root/'tools/perf/call_phase.py'
        original=path.read_bytes();path.write_bytes(b'changed observer contract')
        self.assertEqual(gui.select(self.root),gui.NORMAL)
        path.write_bytes(original)
        self.assertEqual(gui.select(self.root),gui.OPTIMIZED)
        path.unlink()
        self.assertEqual(gui.select(self.root),gui.NORMAL)

    def test_shared_profile_build_is_selected_with_explicit_unmeasured_provenance(self):
        import profile_bundle
        receipt=valid_shared()
        receipt.update(inputs=gui.inputs(self.root),binary_sha256=gui.digest(self.binary),
                       normal_binary_sha256=gui.digest(self.root/gui.NORMAL),
                       qualification_inputs=gui.qualification_inputs(self.root))
        for key in ('inputs','qualification_inputs'):
            receipt['producer_qualification'][key]=receipt[key]
        objects=self.root/'objects';counts=self.root/'counts'
        for index,name in enumerate(profile_bundle.HOT_OBJECTS):
            obj=objects/name;obj.parent.mkdir(parents=True,exist_ok=True);obj.write_bytes(b'fixture object')
            path=profile_bundle.consumed_profile(objects,counts,name)
            path.parent.mkdir(parents=True,exist_ok=True);path.write_bytes(b'adcg-fixture'+bytes([index]))
        hashes={name:gui.digest(profile_bundle.consumed_profile(objects,counts,name))
                for name in profile_bundle.HOT_OBJECTS}
        receipt['profile_sha256']=hashes
        receipt['producer_qualification']['profile_sha256']=hashes
        archive=self.root/'shared.tar.gz'
        profile_bundle.write_bundle(archive,objects,counts,inputs=receipt['inputs'],
            compiler=receipt['profile_compiler'],build=receipt['profile_build'],
            qualification=receipt['producer_qualification'])
        receipt['bundle_sha256']=gui.digest(archive)
        report=self.root/'consumed.json';report.write_text(json.dumps(receipt))
        gui.publish_shared(self.root,self.binary,report,archive)
        self.assertEqual(gui.select(self.root),gui.OPTIMIZED)
        installed=json.loads((self.root/gui.MANIFEST).read_text())
        self.assertEqual(installed['validation_kind'],'shared-profile-build')
        self.assertIs(installed['validation']['local_runtime_qualified'],False)
        archive.write_bytes(b'changed after import')
        with self.assertRaises(ValueError):gui.publish_shared(self.root,self.binary,report,archive)
        self.assertEqual(gui.select(self.root),gui.OPTIMIZED)
        installed['validation']['profile_sha256']={}
        (self.root/gui.MANIFEST).write_text(json.dumps(installed))
        self.assertEqual(gui.select(self.root),gui.NORMAL)

    def test_source_changes_and_inventory(self):
        self.publish()
        source = self.root / "src/core.c"
        source.write_text("changed source\n")
        self.assertEqual(gui.select(self.root), gui.NORMAL)
        source.write_text("original source\n")
        self.assertEqual(gui.select(self.root), gui.OPTIMIZED)
        extra = self.root / "src/added.h"
        extra.write_text("new header\n")
        self.assertEqual(gui.select(self.root), gui.NORMAL)
        extra.unlink()
        source.unlink()
        self.assertEqual(gui.select(self.root), gui.NORMAL)

    def test_build_flags_and_binary(self):
        self.publish()
        (self.root / "Makefile").write_text("changed flags\n")
        self.assertEqual(gui.select(self.root), gui.NORMAL)
        (self.root / "Makefile").write_text("original flags\n")
        installed = self.root / gui.OPTIMIZED
        installed.write_bytes(b"another executable")
        self.assertEqual(gui.select(self.root), gui.NORMAL)

    def test_native_sms_runtime_is_part_of_the_qualification(self):
        directory = self.root / "tools"
        directory.mkdir(exist_ok=True)
        modules = [directory / name for name in
                   ("gsm_link_storage_worker.py", "gsm_link_sms_store.py", "gsm_link_sms_journal.py",
                    "gsm_link_sms_reports.py")]
        for path in modules:
            path.write_text("qualified runtime\n")
        self.record(); self.publish()
        for path in modules:
            with self.subTest(module=path.name):
                path.write_text("changed runtime\n")
                self.assertEqual(gui.select(self.root), gui.NORMAL)
                path.write_text("qualified runtime\n")
                self.assertEqual(gui.select(self.root), gui.OPTIMIZED)
                path.unlink()
                self.assertEqual(gui.select(self.root), gui.NORMAL)
                path.write_text("qualified runtime\n")

    def test_explicit_normal_build_override(self):
        self.publish()
        normal = self.root / gui.NORMAL
        normal.write_bytes(b"explicit diagnostic build")
        self.assertEqual(gui.select(self.root), gui.NORMAL)
        with self.assertRaises(ValueError):
            self.publish()
        normal.write_bytes(b"normal lean executable")
        self.assertEqual(gui.select(self.root), gui.OPTIMIZED)

    def test_native_link_sdk_inventory_and_content_are_bound(self):
        paths = [self.root / name for name in (
            "third_party/openssl/extract.sh",
            "third_party/openssl/debs/libssl-dev-fixture.deb",
            "build/sysroot-openssl/usr/include/openssl/ssl.h",
            "build/sysroot-openssl/usr/include/x86_64-linux-gnu/openssl/configuration.h",
            "build/sysroot-openssl/usr/lib/x86_64-linux-gnu/libcrypto.so.3")]
        for path in paths:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(b"qualified dependency")
        self.record(); self.publish()
        for path in paths:
            with self.subTest(dependency=path.name):
                path.write_bytes(b"different dependency")
                self.assertEqual(gui.select(self.root), gui.NORMAL)
                path.write_bytes(b"qualified dependency")
                self.assertEqual(gui.select(self.root), gui.OPTIMIZED)
                path.unlink()
                self.assertEqual(gui.select(self.root), gui.NORMAL)
                path.write_bytes(b"qualified dependency")
        extra = self.root / "build/sysroot-openssl/usr/include/openssl/added.h"
        extra.write_bytes(b"new dependency")
        self.assertEqual(gui.select(self.root), gui.NORMAL)
        extra.unlink()
        stamp = self.root / "build/sysroot-openssl/.extracted"
        stamp.touch()
        (self.root / "build/unrelated.o").write_bytes(b"irrelevant build artifact")
        self.assertEqual(gui.select(self.root), gui.OPTIMIZED)

    def test_rejected_publication_keeps_valid_artifact(self):
        self.publish()
        installed = (self.root / gui.OPTIMIZED).read_bytes()
        manifest = (self.root / gui.MANIFEST).read_bytes()
        proof = json.loads(self.proof.read_text())
        proof["checks"]["rom6"] = False
        self.proof.write_text(json.dumps(proof))
        with self.assertRaises(ValueError):
            self.publish()
        self.assertEqual((self.root / gui.OPTIMIZED).read_bytes(), installed)
        self.assertEqual((self.root / gui.MANIFEST).read_bytes(), manifest)

    def test_legacy_or_skipped_network_proof_is_never_selected_or_published(self):
        self.publish()
        installed = (self.root / gui.OPTIMIZED).read_bytes()
        for network in ({}, {"skipped": "release build"}):
            proof = json.loads(self.proof.read_text())
            proof["network"] = network
            self.proof.write_text(json.dumps(proof))
            with self.assertRaises(ValueError):
                self.publish()
            self.assertEqual((self.root / gui.OPTIMIZED).read_bytes(), installed)
            manifest = json.loads((self.root / gui.MANIFEST).read_text())
            manifest["validation"]["network"] = network
            (self.root / gui.MANIFEST).write_text(json.dumps(manifest))
            self.assertEqual(gui.select(self.root), gui.NORMAL)

    def test_incomplete_or_stale_proof(self):
        (self.root / "src/core.c").write_text("new source\n")
        with self.assertRaises(ValueError):
            self.publish()
        self.record()
        proof = json.loads(self.proof.read_text())
        proof["active_throughput_ratio"] = 1.0
        self.proof.write_text(json.dumps(proof))
        with self.assertRaises(ValueError):
            self.publish()
        self.assertFalse((self.root / gui.OPTIMIZED).exists())

    def test_bad_manifest_and_permissions(self):
        self.publish()
        (self.root / gui.OPTIMIZED).chmod(0o644)
        self.assertEqual(gui.select(self.root), gui.NORMAL)
        (self.root / gui.MANIFEST).write_text("invalid json")
        self.assertEqual(gui.select(self.root), gui.NORMAL)


class ThreadedTimingTest(unittest.TestCase):
    def test_compile_out_is_a_failure_before_any_process_starts(self):
        import qualify_threaded_gui as qualifier
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "build").mkdir()
            for name in ("dct3_link_relayd", "dct3_link_peer", "candidate"):
                (root / "build" / name).write_bytes(b"link compiled out")
            with patch.object(qualifier, "ROOT", root), patch.object(subprocess, "Popen") as spawn:
                with self.assertRaisesRegex(ValueError, "cannot be skipped"):
                    qualifier.check_networked(root, root / "build/candidate", root / "unused-pcm")
                spawn.assert_not_called()

    def test_declared_phase_cannot_override_missing_or_disagreeing_bts_facts(self):
        from qualify_threaded_gui import steady_rows
        from call_phase import classify
        from test_perf_call_phase import facts
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            sample = facts()
            row = dict(classify(sample), wall=0, cycles=0, phase_source="bts_protocol", facts=sample)
            for bad in (dict(row, facts=None), dict(row, phase="idle"),
                        dict(row, phase_source="cumulative-decoded")):
                (directory / "capture.phase.jsonl").write_text(json.dumps(bad) + "\n")
                with self.assertRaises(ValueError):
                    steady_rows(directory, "active")

    def test_stable_window_breaks_on_stalled_speech_or_reassignment(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/perf"))
        self.addCleanup(sys.path.pop, 0)
        from qualify_threaded_gui import rate, steady_rows
        from call_phase import classify
        from test_perf_call_phase import facts

        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            rows = []
            for i, (channel, frames) in enumerate(((1, 1), (1, 2), (1, 2), (2, 3),
                                                    (2, 4), (2, 5), (2, 6))):
                sample = facts()
                sample["assignment"]["arfcn"] = sample["latest"]["arfcn"] = channel
                sample["sequence"] = sample["latest"]["seq"] = i + 1
                sample["decoded"] = frames
                row = classify(sample)
                row.update(facts=sample, phase_source="bts_protocol",
                           wall=5_000_000_000 * i, cycles=65_000_000 * i)
                rows.append(row)
            (directory / "capture.phase.jsonl").write_text(
                "".join(json.dumps(row) + "\n" for row in rows))
            stable = steady_rows(directory, "active")
            self.assertEqual(stable, rows[3:])
            self.assertAlmostEqual(rate(stable, 200_000_000, 330_000_000), 1.0)


class LauncherDefaultsTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        shutil.copy2(Path(__file__).resolve().parents[1] / "run", self.root / "run")
        self.firmware = self.root / "fixture.fls"
        self.firmware.touch()
        self.output = self.root / "seen.json"
        for directory in ("src", "third_party", "tools", "mk"):
            (self.root / directory).mkdir()
        (self.root / "Makefile").touch()
        for binary in (gui.NORMAL, gui.OPTIMIZED, Path("build/dct3_boot_trace")):
            exe = self.root / binary
            exe.parent.mkdir(parents=True, exist_ok=True)
            exe.write_text("#!/usr/bin/env python3\nimport json, os, sys\n"
                           "settings = dict(os.environ, TEST_BINARY=sys.argv[0])\n"
                           "with open(os.environ['SEEN'], 'w') as f: json.dump(settings, f)\n")
            exe.chmod(0o755)

    def launch(self, *args, **knobs):
        env = dict(PATH=os.defpath, HOME=str(self.root), DISPLAY=":0",
                   FW=str(self.firmware), SEEN=str(self.output), **knobs)
        subprocess.run([self.root / "run", *args], env=env, stdout=subprocess.DEVNULL, check=True)
        return json.loads(self.output.read_text())

    def test_defaults_and_override_precedence(self):
        defaults = self.launch("3310", "gui", "DSP54_COSIM=1")
        self.assertEqual([defaults[k] for k in (
            "DSP54_EXEC", "DSP54_THREAD_SCHED", "DSP54_THREAD_WINDOW",
            "DCT3_GUI_MCU_WORKER", "GUICOSIM")],
            ["inline", "parallel", "64", "1", "1"])
        self.assertNotIn("GUI_PERF", defaults)
        changed = self.launch("3330", "gui-pgo", "DSP54_THREAD_WINDOW=128",
                              DSP54_COSIM="1", DSP54_THREAD_WINDOW="32",
                              DSP54_THREAD_SCHED="exact", DSP54_EXEC="threaded")
        self.assertEqual([changed[k] for k in (
            "DSP54_EXEC", "DSP54_THREAD_SCHED", "DSP54_THREAD_WINDOW")],
            ["threaded", "exact", "128"])

    def test_5510_gsm_worker_and_overrides(self):
        # No proprietary music images are needed to test launcher arguments.
        args = ("5510", "gui", "cosim=1", "MU4_DIR=")
        defaults = self.launch(*args)
        keys = ("DSP54_EXEC", "DSP54_THREAD_SCHED", "DSP54_THREAD_WINDOW",
                "DCT3_GUI_MCU_WORKER")
        self.assertEqual([defaults[k] for k in keys], ["threaded", "parallel", "64", "1"])
        self.assertEqual(self.launch(*args, DSP54_EXEC="inline")["DSP54_EXEC"], "inline")
        self.assertEqual(self.launch(*args, "DSP54_EXEC=inline",
                                     DSP54_EXEC="threaded")["DSP54_EXEC"], "inline")
        self.assertNotIn("DSP54_EXEC", self.launch(*args, "cosim=0"))

    def test_cosim_alias_precedence(self):
        for alias in ("cosim", "COSIM"):
            self.assertEqual(self.launch("3310", "gui", **{alias: "1"})["DSP54_COSIM"], "1")
            self.assertEqual(self.launch("3310", "gui", f"{alias}=1", DSP54_COSIM="0")
                             ["DSP54_COSIM"], "1")
            self.assertNotIn("DSP54_COSIM", self.launch("3310", "gui", f"{alias}=0", DSP54_COSIM="1"))

    def test_standard_gui_builds_and_gui_budget(self):
        selector = self.root / "tools/perf/gui_binary.py"
        selector.parent.mkdir(parents=True, exist_ok=True)
        selector.write_text(f"print({str(gui.OPTIMIZED)!r})\n")
        local = Path("build/dct3_boot_trace_gui_cosim")
        shutil.copy(self.root / gui.NORMAL, self.root / local)
        env = self.launch("3310", "gui", "4000", "cosim=1")
        self.assertEqual((env["TEST_BINARY"], env["GUIQUITAT"]), (str(gui.NORMAL), "4000"))
        self.assertEqual(self.launch("3310", "gui-pgo", "cosim=1")["TEST_BINARY"], str(gui.OPTIMIZED))

    def test_car_phone_uses_shared_native_executables(self):
        # Only the launcher is under test here. Check its two inputs without
        # requiring a radio dump, service tool or pre-existing board.
        chip = Path("firmware/6090/NME-3/nvram/nme-3-v513-canonical.bin")
        (self.root / chip).parent.mkdir(parents=True)
        (self.root / chip).write_bytes(bytes(8192))
        (self.root / "tools/prepare_6090.py").write_text(
            "import sys\n"
            f"assert sys.argv[1:] == ['--check', {str(self.firmware)!r}, {str(chip)!r}]\n")
        for scenario, binary in (("gui", gui.NORMAL), ("gui-reset", gui.NORMAL),
                                 ("gui-pgo", gui.OPTIMIZED), ("boot", "build/dct3_boot_trace")):
            with self.subTest(scenario=scenario):
                env = self.launch("6090", scenario, "4000", "HS_SIM_PROFILE=telstra")
                self.assertEqual(env["TEST_BINARY"], str(binary))
                self.assertEqual(env["EE5110"], str(chip))
                self.assertEqual(env["HS_SIM_PROFILE"], "telstra")
                self.assertEqual(env["DSP54_COSIM"], "1")
                if scenario != "boot":
                    self.assertEqual(env["GUIQUITAT"], "4000")
        hle = self.launch("6090", "gui", "HLE_COLD_BOOT=1")
        self.assertEqual(hle["TEST_BINARY"], str(gui.NORMAL))
        self.assertNotIn("DSP54_COSIM", hle)
        self.assertEqual(hle["HLE_COLD_BOOT"], "1")

    def test_cosim_opt_out_and_scope(self):
        for args, env in [
            (("3310", "gui"), {}),
            (("3310", "gui"), {"DSP54_COSIM": "0"}),
            (("3310", "gui", "DSP54_COSIM=0"), {"DSP54_COSIM": "1"}),
            (("3310", "gui", "DSP54_COSIM=1", "DSP54_COSIM=0"), {}),
        ]:
            actual = self.launch(*args, **env)
            self.assertNotIn("DSP54_COSIM", actual)
            self.assertNotIn("DSP54_EXEC", actual)
            self.assertNotIn("GUI_RENDER_HZ", actual)
        self.assertEqual(self.launch("3310", "gui", "DSP54_COSIM=0", "DSP54_COSIM=1")
                         ["DSP54_EXEC"], "inline")
        for model in ("3310", "3330", "5110", "8290"):
            self.assertNotIn("DSP54_EXEC", self.launch(model, "boot", DSP54_COSIM="1"))

    def test_cosim_gui_defaults_across_models(self):
        keys = ("DSP54_COSIM", "DSP54_EXEC", "DSP54_THREAD_SCHED", "DSP54_THREAD_WINDOW",
                "GUIVSYNC", "GUI_RENDER_HZ")
        expected = ["1", "inline", "parallel", "64", "0", "15"]
        for model, scenario in (("3330", "gui"), ("5110", "gui-reset"), ("7110", "gui-pgo")):
            with self.subTest(model=model):
                env = self.launch(model, scenario, "DSP54_COSIM=1")
                self.assertEqual([env[k] for k in keys], expected)
        for model in ("3610", "8290", "8890"):
            with self.subTest(model=model):
                env = self.launch(model, "gui")
                self.assertEqual([env[k] for k in keys], expected)
                self.assertNotIn("DSP54_EXEC", self.launch(model, "gui", "DSP54_COSIM=0"))

    def test_paced_gui_defaults_and_overrides(self):
        defaults = self.launch("3310", "gui", DSP54_COSIM="1")
        self.assertEqual((defaults["GUIVSYNC"], defaults["GUI_RENDER_HZ"]), ("0", "15"))
        self.assertNotIn("GUIREALTIME", defaults)  # SDL chooses desktop vs. dummy.
        knobs = self.launch("3310", "gui", "GUI_RENDER_HZ=30", DSP54_COSIM="1",
                            GUI_RENDER_HZ="20", GUIVSYNC="1", GUIREALTIME="0")
        self.assertEqual([knobs[k] for k in ("GUI_RENDER_HZ", "GUIVSYNC", "GUIREALTIME")],
                         ["30", "1", "0"])

    def test_gui_cosim_defaults_to_a51_with_the_software_sim(self):
        cipher = "GSM_BTS_CIPHER"
        for model, scenario in (("3310", "gui"), ("3610", "gui-pgo")):
            self.assertEqual(self.launch(model, scenario, "cosim=1")[cipher], "A5/1")
        self.assertEqual(self.launch("3310", "gui", "cosim=1", GSM_BTS_CIPHER="A5/0")[cipher], "A5/0")
        self.assertEqual(self.launch("3310", "gui", "cosim=1", "GSM_BTS_CIPHER=A5/0")[cipher], "A5/0")
        self.assertEqual(self.launch("3310", "gui", "cosim=1", "SIM_PROFILE=optus")[cipher], "A5/1")
        for setting in ("SIMABSENT=1", "SIMBRIDGE=/dev/mock"):
            with self.subTest(setting=setting):
                key, value = setting.split("=", 1)
                self.assertNotIn(cipher, self.launch("3310", "gui", "cosim=1", setting))
                self.assertNotIn(cipher, self.launch("3310", "gui", "cosim=1", **{key: value}))
        self.assertNotIn(cipher, self.launch("3310", "gui"))
        self.assertNotIn(cipher, self.launch("3310", "boot", "cosim=1"))


class PromotionCompilerTest(unittest.TestCase):
    def test_promotion_only_reuses_a_matching_compiler_and_build(self):
        import train_threaded_gui as promotion

        build = {"profile_identity": "llvm-ir-indexed-v1", "target_flags": ["-march=native"]}
        compiler = {"version": "21.1.8", "target": "x86_64-linux-gnu"}
        inputs = {"qualification": "current"}
        cases = (
            (build, compiler, True),
            (build, {**compiler, "version": "15.2.0"}, False),
            ({**build, "target_flags": []}, compiler, False),
        )
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "src/relay").mkdir(parents=True)
            manifest = root / promotion.gui_binary.MANIFEST
            manifest.parent.mkdir(parents=True)
            for saved_build, saved_compiler, reusable in cases:
                with self.subTest(build=saved_build, compiler=saved_compiler):
                    validation = dict(measurements=dict(ordinary={}, file={}, idle={}),
                                      pacing=dict(file={}, idle={}), profile_build=saved_build,
                                      profile_compiler=saved_compiler,
                                      training_workloads=list(promotion.TRAINING_WORKLOADS),
                                      qualification_inputs=inputs)
                    manifest.write_text(json.dumps({"validation": validation}))
                    with (patch.object(sys, "argv", ["promote"]), patch.dict(os.environ, {}, clear=True),
                          patch.object(promotion, "ROOT", root),
                          patch.object(promotion.gui_binary, "select", return_value=promotion.gui_binary.OPTIMIZED),
                          patch.object(promotion.gui_binary, "digest", return_value="other firmware"),
                          patch.object(promotion, "training_build_identity", return_value=(build, compiler)),
                          patch.object(promotion, "training_inputs_match", return_value=True),
                          patch.object(promotion, "qualification_inputs", return_value=inputs),
                          patch("builtins.print") as printed):
                        if reusable:
                            promotion.main()
                            printed.assert_called_once_with(f"Already qualified: {promotion.gui_binary.OPTIMIZED}")
                        else:
                            with self.assertRaisesRegex(ValueError, "ROM6 and ROM4 fixtures required"):
                                promotion.main()


if __name__ == "__main__":
    unittest.main()
