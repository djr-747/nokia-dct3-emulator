"""Acceptance orchestration must not silently skip scenarios or reuse secrets."""
import contextlib
import importlib.util
import io
from pathlib import Path
import stat
import struct
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('link_acceptance', ROOT/'tools/link_acceptance.py')
link = importlib.util.module_from_spec(spec)
spec.loader.exec_module(link)


class AcceptanceConfigTests(unittest.TestCase):
    def test_mt_coordination_requires_line_buffering_tool_without_silent_fallback(self):
        with patch.object(link.shutil, 'which', return_value=None):
            with self.assertRaisesRegex(link.Failure, 'coreutils stdbuf'):
                link.stdio_buffer_tool()

    def test_c_stdout_registration_is_visible_before_child_exit(self):
        try:
            tool = link.stdio_buffer_tool()
        except link.Failure:
            self.skipTest('GNU coreutils not installed on this test host')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'stdout.txt'
            with path.open('wb') as stream:
                proc = subprocess.Popen([tool, '-oL', '-eL', sys.executable, '-c',
                    'import ctypes,time; ctypes.CDLL(None).printf(b"registration\\n"); time.sleep(5)'],
                    stdout=stream, stderr=subprocess.DEVNULL)
                try:
                    deadline = time.monotonic()+3
                    while time.monotonic() < deadline and b'registration\n' not in path.read_bytes():
                        time.sleep(0.02)
                    self.assertIn(b'registration\n', path.read_bytes())
                    self.assertIsNone(proc.poll(), 'event must arrive before child shutdown')
                finally:
                    proc.terminate()
                    proc.wait(timeout=5)

    def test_incoming_rejection_cannot_pass_on_network_timeout_clear(self):
        for origin, cause, handset_rejected, expected in (
                (1, 17, True, True), (2, 17, True, True),
                (2, 17, False, False), (4, 19, True, False),
                (4, 19, False, False), (2, 16, True, False)):
            report = dict(clears=1, connects=0, last_clear_origin=origin,
                          last_clear_cause=cause,
                          milestones=[dict(event='mo-alerting')])
            log = '[gsm-link] mt-alerting observed\n'
            if handset_rejected:
                log += '[gsm-link] leg disconnected mo=0 origin=1 cause=17\n'
            fake = SimpleNamespace(checks=link.Checks(), start_relay=lambda: None,
                run_emu=lambda *args, **kwargs: log,
                wait_peer=lambda *args: report, check_emu_log=lambda *args, **kwargs: None,
                cleanup=lambda: None)
            with patch.object(link, 'Run', return_value=fake):
                run = link.scen_mt_handset_reject(object())
            self.assertEqual(run.checks.ok, expected)

    def test_mt_caller_waits_for_bts_registration_not_private_servewatch(self):
        with tempfile.TemporaryDirectory() as directory:
            ctx = link.Ctx(directory)
            ctx.cert = 'test-cert'
            run = link.Run(ctx, 'mt-order')
            path = Path(run.dir)/'emu.log'
            calls = []
            child = SimpleNamespace(poll=lambda: None, wait=lambda **kwargs: None, returncode=0)
            def spawn(argv, env, logname, **kwargs):
                calls.append(argv)
                if len(calls) == 1:
                    path.write_text('[servewatch] 00 -> 01\n')
                else:
                    self.assertIn('[gsm-link] registration ready (BTS-observed)', path.read_text())
                return child
            def registration(_delay):
                with path.open('a') as stream:
                    stream.write('[gsm-link] registration ready (BTS-observed)\n')
            with patch.object(run, 'spawn', side_effect=spawn), \
                    patch.object(link.shutil, 'which', return_value='/test/stdbuf'), \
                    patch.object(link.time, 'sleep', side_effect=registration) as sleeper:
                log = run.run_emu(1000, [], False, peer_after_registration={
                    'LINK_PEER_ORIGINATE': '700001', 'LINK_PEER_ORIGINATE_DELAY_MS': '0'})
            sleeper.assert_called_once()
            self.assertEqual(calls[1], [link.PEER])
            self.assertIn('BTS-observed', log)
            self.assertEqual(run.metrics['dsp_environment']['DSP54_THREAD_WINDOW'], '64')

    def test_scenarios_explicitly_select_threaded_w64_or_inline(self):
        with tempfile.TemporaryDirectory() as directory:
            ctx = link.Ctx(directory)
            ctx.cert = 'test-cert'
            run = link.Run(ctx, 'mode')
            env = run.emu_env([], media=False)
            self.assertEqual(env['DSP54_EXEC'], 'threaded')
            self.assertEqual(env['DSP54_THREAD_SCHED'], 'parallel')
            self.assertEqual(env['DSP54_THREAD_WINDOW'], '64')
            self.assertEqual(env['DSP54_JIT'], '0')
            ctx.dsp_exec = 'inline'
            env = run.emu_env([], media=False)
            self.assertEqual(env['DSP54_EXEC'], 'inline')
            self.assertNotIn('DSP54_THREAD_SCHED', env)

    def test_cipher_mode_requires_registration_and_service_evidence(self):
        complete = '[rf] AUTH-TRACE DROP reason=CIPHER-COMPLETE-DECODED\n'
        service = '[rf] AUTH-TRACE DROP reason=SERVICE-DOWNLINK-CIPHER-ENABLED\n'
        connected = '[gsm-link] leg connected\n'
        cases = (('A5/1', complete + service + connected, True),
                 ('A5/1', connected, False),
                 ('A5/1', complete + connected, False),
                 ('A5/1', complete + connected + service, False),
                 ('A5/1', complete + service + connected * 2, False),
                 ('A5/0', connected, True),
                 ('A5/0', complete + service + connected, False))
        with tempfile.TemporaryDirectory() as directory:
            for index, (mode, log, expected) in enumerate(cases):
                with self.subTest(mode=mode, log=log):
                    ctx = link.Ctx(directory, cipher=mode)
                    ctx.cert = 'test-cert'
                    run = link.Run(ctx, 'cipher-%d' % index)
                    (Path(run.dir)/'emu.log').write_text(log)
                    child = SimpleNamespace(wait=lambda **kwargs: None, returncode=0)
                    with patch.object(run, 'spawn', return_value=child) as spawn:
                        run.run_emu(1000, [], False)
                    self.assertEqual(spawn.call_args.args[1]['GSM_BTS_CIPHER'], mode)
                    self.assertEqual(run.metrics['cipher'], mode)
                    self.assertEqual(run.checks.ok, expected)

    def test_parity_preserves_actual_pairs_and_matching_dsp_settings(self):
        disabled = [10, 20, 30, 40, 50]
        enabled = [30, 80, 5, 60, 20]
        times = [value for d, e in zip(disabled, enabled)
                 for value in (0, 60/d, 0, 60/e)]
        envs = []
        def execute(argv, **kwargs):
            Path(argv[3]).write_text('00 -> 01\n')
            envs.append(kwargs['env'])
            return SimpleNamespace(returncode=0)
        with tempfile.TemporaryDirectory() as directory:
            ctx = link.Ctx(directory)
            ctx.cert = 'test-cert'
            with patch.object(link.Run, 'start_relay'), patch.object(link.Run, 'spawn'), \
                    patch.object(link.Run, 'cleanup'), patch.object(link.time, 'sleep'), \
                    patch.object(link.time, 'monotonic', side_effect=times), \
                    patch.object(link.subprocess, 'run', side_effect=execute):
                run = link.scen_parity_pair(ctx)
        # Sorting both input series before pairing would incorrectly give 1.0.
        self.assertEqual(run.metrics['parity_ratio_median_of_pairs'], 1.5)
        self.assertEqual(len(run.metrics['paired_steps_per_sec']), 5)
        self.assertTrue(all(env['DSP54_EXEC'] == 'threaded' and
                            env['DSP54_THREAD_WINDOW'] == '64' for env in envs))
        self.assertTrue(all(('GSM_LINK' in env) == bool(i % 2) for i, env in enumerate(envs)))

    def test_uncommitted_preview_does_not_report_literal_head_as_revision(self):
        with tempfile.TemporaryDirectory() as directory:
            subprocess.run(['git', 'init', '-q', directory], check=True)
            self.assertIsNone(link.source_revision(directory))
            subprocess.run(['git', '-C', directory, '-c', 'user.name=Test',
                '-c', 'user.email=test@example.invalid', 'commit', '--allow-empty',
                '-qm', 'fixture'], check=True)
            self.assertRegex(link.source_revision(directory), r'^[0-9a-f]{40,64}$')

    def test_media_resets_require_explicit_peer_call_boundaries(self):
        def record(seq, timestamp):
            return struct.pack('<QQB', seq, timestamp, 1)+bytes(33)
        records = [record(100, 320), record(101, 480), record(300, 0), record(301, 160)]
        report = {'connects': 2, 'milestones': [
            {'event': 'page', 'dl_frames': 0},
            {'event': 'mt-connected', 'dl_frames': 0},
            {'event': 'page', 'dl_frames': 2},
            {'event': 'mt-connected', 'dl_frames': 2}]}
        starts, connects = link.media_call_boundaries(report, len(records))
        self.assertEqual(connects, [0, 2])
        self.assertTrue(link.media_progression(records, starts))
        self.assertFalse(link.media_progression(records, [0]))
        with self.assertRaises(link.Failure):
            link.media_call_boundaries({'connects': 2, 'milestones': []}, len(records))
        records[-1] = record(300, 160)
        self.assertFalse(link.media_progression(records, starts))

    def test_preanswer_radio_stays_validated_and_decoder_state_is_preserved(self):
        report = {'connects': 1, 'milestones': [
            {'event': 'originate', 'dl_frames': 0},
            {'event': 'mo-connected', 'dl_frames': 2}]}
        starts, connects = link.media_call_boundaries(report, 4)
        records = [struct.pack('<QQB', i+1, i*160, 1)+bytes(33) for i in range(4)]
        self.assertTrue(link.media_progression(records, starts))
        # Reset just before CONNECT still fails, despite valid control boundaries.
        records[2] = struct.pack('<QQB', 1, 0, 1)+bytes(33)
        self.assertFalse(link.media_progression(records, starts))
        pcm = [16]*320+[1000]*320
        voice, peaks = link.connected_voice(pcm, starts, connects)
        self.assertEqual(voice, [1000]*320)
        self.assertEqual(peaks, [16])
        pcm[159] = -1000
        _, peaks = link.connected_voice(pcm, starts, connects)
        self.assertFalse(all(peak <= 32 for peak in peaks))
        # Codec initialization is decoded from admission, not restarted at answer.
        raw = bytes([0xD0])+bytes(32)
        records = [struct.pack('<QQB', i+1, i*160, 0)+raw for i in range(4)]
        with patch.object(link.GSM, 'gsm_create', wraps=link.GSM.gsm_create) as create:
            decoded, _ = link.decode_logged_voice(records, starts)
        self.assertEqual(len(decoded), 640)
        self.assertEqual(create.call_count, 1)

    def test_media_boundaries_reject_missing_reordered_or_overlapping_control(self):
        def milestone(event, frame):
            return {'event': event, 'dl_frames': frame}
        for milestones in ([milestone('mo-connected', 0)],
                [milestone('mo-connected', 1), milestone('originate', 0)],
                [milestone('originate', 1), milestone('mo-connected', 0)],
                [milestone('originate', 0), milestone('page', 2), milestone('mt-connected', 2)],
                [milestone('originate', 0), milestone('mo-connected', 3),
                 milestone('page', 2), milestone('mt-connected', 2)]):
            with self.subTest(milestones=milestones), self.assertRaises(link.Failure):
                link.media_call_boundaries({'connects': sum(
                    m['event'].endswith('-connected') for m in milestones),
                    'milestones': milestones}, 4)

    def test_sid_has_no_speech_payload_and_does_not_enter_speech_decoder(self):
        sid = struct.pack('<QQB', 1, 0, 1)+bytes(33)
        with patch.object(link.GSM, 'gsm_decode', side_effect=AssertionError('SID must not be decoded')):
            pcm, bad = link.decode_logged_voice([sid], [0])
        self.assertEqual((len(pcm), bad), (160, 0))
        _, bad = link.decode_logged_voice([sid[:-1]+b'\x01'], [0])
        self.assertEqual(bad, 1)
        _, bad = link.decode_logged_voice([sid[:16]+b'\0'+sid[17:]], [0])
        self.assertEqual(bad, 1)

    def test_parent_diagnostics_are_not_inherited_and_capture_respects_hard_limit(self):
        with patch.dict('os.environ', {'DSP54_PRIVATE_OBS': '1', 'POKE': 'bad',
                                       'GSM_LINK_SECRET_FILE': '/live-secret'}):
            env = link.clean_environment()
        self.assertFalse(set(env) & {'DSP54_PRIVATE_OBS', 'POKE', 'GSM_LINK_SECRET_FILE'})
        with patch.object(link.resource, 'getrlimit', return_value=(16*1024**2, 32*1024**2)):
            self.assertEqual(link.capture_megabytes(), 16)

    def test_unknown_or_empty_selection_cannot_report_success(self):
        for options in (['--only', 'typo'], ['--only', ',,'],
                        ['--only', 'pgo', '--skip-pgo']):
            with self.subTest(options=options), patch('sys.argv', ['acceptance', *options]):
                with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as exc:
                    link.main()
                self.assertEqual(exc.exception.code, 2)

    def test_secret_files_are_private_exclusive_and_fresh_per_run(self):
        with tempfile.TemporaryDirectory() as directory:
            ctx = link.Ctx(directory, relay_worker='/separate-relay/tools/worker.py')
            ctx.cert, ctx.key = 'test-cert', 'test-key'
            records = []
            for name in ('first', 'second'):
                run = link.Run(ctx, name)
                def spawn(argv, env, logname):
                    records.append(argv)
                    (Path(run.dir)/logname).write_text('listening\n')
                    class Child:
                        def poll(self):
                            return None
                    return Child()
                with patch.object(run, 'spawn', side_effect=spawn):
                    run.start_relay()
                for filename in ('creds.txt', 'secret-dev-a.hex', 'secret-dev-b.hex'):
                    path = Path(run.dir)/filename
                    self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o600)
                    with self.assertRaises(FileExistsError):
                        link.open_private(path)
                self.assertEqual(records[-1][-2:], ['--sms-worker', ctx.relay_worker])
                database = records[-1].index('--sms-database')
                self.assertEqual(records[-1][database+1], str(Path(run.dir)/'relay-sms.sqlite'))
            self.assertNotEqual((Path(directory)/'first/secret-dev-a.hex').read_bytes(),
                                (Path(directory)/'second/secret-dev-a.hex').read_bytes())


if __name__ == '__main__':
    unittest.main()
