"""Credential profile safety; does not boot a handset or contact a service."""
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import unittest
import subprocess
import sys
import hashlib
import io
import secrets
import tarfile
from contextlib import ExitStack
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))

spec = importlib.util.spec_from_file_location('gsm_link_profile', Path(__file__).resolve().parents[1] / 'tools/gsm_link.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
import link_firmware as firmware


class ProfileTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)
        module.atomic_write(self.path / 'profile.json', json.dumps({
            'deviceId': 'device-abcdefghijkl', 'credentialId': 'cred-abcdefghijkl',
            'extension': '700001', 'relay': {'host': 'relay.example.com', 'port': 443, 'sni': 'relay.example.com'},
        }).encode())
        module.atomic_write(self.path / 'secret.hex', b'11' * 32)

    def test_private_files_epoch_and_overrides(self):
        env, lock = module.launch_environment(self.path, {'GSM_LINK_HOST': 'override.example.com'})
        self.addCleanup(lock.close)
        self.assertEqual(env['GSM_LINK_EPOCH'], '1')
        self.assertEqual(env['GSM_LINK_HOST'], 'override.example.com')
        self.assertEqual(env['DSP54_COSIM'], '1')
        journal = Path(env['GSM_LINK_SMS_DB'])
        self.assertEqual(journal.parent, self.path)
        self.assertTrue(os.get_inheritable(lock.fileno()))
        with self.assertRaisesRegex(ValueError, 'already running'):
            module.launch_environment(self.path, {})
        lock.close()
        env, lock = module.launch_environment(self.path, {})
        self.addCleanup(lock.close)
        self.assertEqual(env['GSM_LINK_EPOCH'], '2')
        self.assertEqual(Path(env['GSM_LINK_SMS_DB']), journal)
        self.assertEqual((self.path / 'epoch.json').stat().st_mode & 0o777, 0o600)

    def test_sms_journal_tracks_device_and_respects_explicit_path_or_disable(self):
        def launch(overrides):
            env, lock = module.launch_environment(self.path, overrides)
            lock.close()
            return env['GSM_LINK_SMS_DB']
        original = launch({})
        identity = {'GSM_LINK_DEVICE_ID': 'different-device',
                    'GSM_LINK_CRED_ID': 'different-credential',
                    'GSM_LINK_SECRET_FILE': '/private/other.hex'}
        other = launch(identity)
        self.assertNotEqual(original, other)
        self.assertEqual(Path(other).parent, self.path)
        self.assertEqual(launch(dict(identity, GSM_LINK_CRED_ID='rotated-credential')), other)
        self.assertEqual(launch({}), original)
        self.assertEqual(launch({'GSM_LINK_SMS_DB': '/private/explicit.sqlite3'}), '/private/explicit.sqlite3')
        self.assertEqual(launch({'GSM_LINK_SMS_DB': '0'}), '0')

    def test_partial_identity_and_public_profile_refused(self):
        with self.assertRaisesRegex(ValueError, 'together'):
            module.launch_environment(self.path, {'GSM_LINK_CRED_ID': 'different'})
        (self.path / 'profile.json').chmod(0o644)
        with self.assertRaisesRegex(ValueError, 'private'):
            module.launch_environment(self.path, {})

    def test_invite_validation_and_no_redirect(self):
        token = 'a' * 43
        endpoint, parsed = module.invitation(f'https://retro-phone.com/link/#invite={token}')
        self.assertEqual(endpoint, 'https://retro-phone.com/link/api/enroll')
        self.assertEqual(parsed, token)
        for url in [f'http://retro-phone.com/link/#invite={token}', f'https://user:pass@retro-phone.com/link/#invite={token}', f'https://retro-phone.com/other/#invite={token}']:
            with self.assertRaises(ValueError):
                module.invitation(url)
        with self.assertRaisesRegex(ValueError, 'redirects'):
            module.NoRedirect().redirect_request(None)

    def test_malformed_and_accidental_argument_never_echo_invitation(self):
        token = 'x' * 43
        with self.assertRaises(ValueError) as error:
            module.invitation(f'https://retro-phone.com/link/#{token}')
        self.assertNotIn(token, str(error.exception))
        result = subprocess.run([sys.executable, str(Path(module.__file__)), 'join',
                                 f'https://retro-phone.com/link/#invite={token}'],
                                capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 2)
        self.assertNotIn(token, result.stdout + result.stderr)


class FirmwareTests(unittest.TestCase):
    def test_self_hosted_invitation_without_firmware_never_contacts_another_origin(self):
        calls = []
        class Opener:
            def open(inner, request, timeout):
                calls.append(request)
                return io.BytesIO(b'{"firmware":null}')
        token = secrets.token_urlsafe(32)
        endpoint, returned = module.invitation('https://join.example.org/link/#invite='+token)
        self.assertEqual(endpoint, 'https://join.example.org/link/api/enroll')
        self.assertEqual(returned, token)
        self.assertEqual(firmware.ensure_firmware(self.root, endpoint, token, Opener()), [])
        self.assertEqual(len(calls), 1)
        self.assertEqual(calls[0].full_url, 'https://join.example.org/link/api/invitation')
        self.assertEqual(list(self.root.iterdir()), [])

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.images = {'firmware/3310/stock.fls': b'virgin MCU image',
                       'firmware/dsp/rom6/program.be16': b'dsp program image'}
        self.pins = {name: hashlib.sha256(data).hexdigest() for name, data in self.images.items()}
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(patch.object(firmware, 'IMAGES', self.pins))
        self.raw = self.pack(self.images)
        self.pin(self.raw)

    def pack(self, images, extra=None):
        files = dict(images)
        files[firmware.MANIFEST_PATH] = json.dumps({'schema': 1, 'images': [
            {'path': name, 'sha256': self.pins[name], 'bytes': len(data)}
            for name, data in images.items()]}).encode()
        files[firmware.SUMS_PATH] = ''.join(f'{value}  {name}\n' for name, value in self.pins.items()).encode()
        if extra: files.update(extra)
        stream = io.BytesIO()
        with tarfile.open(fileobj=stream, mode='w:gz') as archive:
            for name, data in files.items():
                entry = tarfile.TarInfo(name); entry.size = len(data)
                archive.addfile(entry, io.BytesIO(data))
        return stream.getvalue()

    def pin(self, raw):
        self.stack.enter_context(patch.object(firmware, 'ARCHIVE_BYTES', len(raw)))
        self.stack.enter_context(patch.object(firmware, 'ARCHIVE_SHA256', hashlib.sha256(raw).hexdigest()))

    def opener(self, *, raw=None):
        calls = []
        metadata = {'firmware': {'url': 'https://files.s3.eu-west-2.amazonaws.com/pinned.tar.gz',
                    'sha256': firmware.ARCHIVE_SHA256, 'bytes': firmware.ARCHIVE_BYTES}}
        data = self.raw if raw is None else raw
        class Opener:
            def open(inner, request, timeout):
                calls.append(request)
                return io.BytesIO(data if isinstance(request, str) else json.dumps(metadata).encode())
        return Opener(), calls

    def test_verified_install_is_private_complete_and_preserves_existing_nvram(self):
        preserved = self.root / 'firmware/3310/stock.fls'
        preserved.parent.mkdir(parents=True)
        preserved.write_bytes(b'user persistent flash/NVRAM')
        installed = firmware.install_pack(self.root, self.raw)
        self.assertEqual(preserved.read_bytes(), b'user persistent flash/NVRAM')
        self.assertNotIn('firmware/3310/stock.fls', installed)
        self.assertEqual(firmware.missing_images(self.root), [])
        for name in installed:
            self.assertEqual((self.root/name).stat().st_mode & 0o777, 0o600)

    def test_download_uses_readonly_preview_and_existing_inputs_skip_network(self):
        opener, calls = self.opener()
        firmware.ensure_firmware(self.root, 'https://retro-phone.com/link/api/enroll', 'a'*43, opener)
        self.assertEqual(calls[0].full_url, 'https://retro-phone.com/link/api/invitation')
        self.assertEqual(json.loads(calls[0].data), {'token': 'a'*43})
        self.assertEqual(len(calls), 2)
        self.assertEqual(firmware.ensure_firmware(self.root, 'unused', 'unused', opener), [])
        self.assertEqual(len(calls), 2)

    def test_bad_checksum_traversal_and_bad_image_install_nothing(self):
        with self.assertRaises(firmware.FirmwareError): firmware.install_pack(self.root, self.raw+b'x')
        for raw in (self.pack(self.images, {'../escape': b'bad'}),
                    self.pack(dict(self.images, **{'firmware/3310/stock.fls': b'changed'}))):
            with self.subTest(packet=len(raw)):
                self.pin(raw)
                with self.assertRaises(firmware.FirmwareError): firmware.install_pack(self.root, raw)
                self.assertEqual(list(self.root.iterdir()), [])

    def test_symlink_parent_cannot_redirect_installation(self):
        outside = self.root / 'outside'; outside.mkdir()
        (self.root/'firmware').symlink_to(outside, target_is_directory=True)
        with self.assertRaises(firmware.FirmwareError): firmware.install_pack(self.root, self.raw)
        self.assertEqual(list(outside.iterdir()), [])

    def test_failed_download_does_not_redeem_and_same_claim_retry_recovers_lost_reply(self):
        profile = self.root/'profile'; profile.mkdir(mode=0o700)
        opener, calls = self.opener(raw=self.raw+b'x')
        value = 'https://retro-phone.com/link/#invite='+'a'*43
        with patch.object(module, 'ROOT', self.root), patch.object(module.getpass, 'getpass', return_value=value), \
             patch.object(module.urllib.request, 'build_opener', return_value=opener):
            with self.assertRaises(firmware.FirmwareError): module.join_profile(profile)
        pending = json.loads((profile/'pending.json').read_text())
        self.assertFalse((profile/'profile.json').exists())
        self.assertTrue(all(not hasattr(item, 'full_url') or not item.full_url.endswith('/enroll') for item in calls))
        base, calls = self.opener()
        enrollments = []
        class Recovery:
            def open(inner, request, timeout):
                if not isinstance(request, str) and request.full_url.endswith('/enroll'):
                    enrollments.append(json.loads(request.data))
                    if len(enrollments) == 1: raise OSError('lost response')
                    return io.BytesIO(json.dumps({'deviceId': 'device-abcdefghijkl',
                        'credentialId': 'cred-abcdefghijkl', 'extension': '700001', 'secret': '11'*32,
                        'relay': {'host': 'relay.example.com', 'sni': 'relay.example.com', 'port': 443}}).encode())
                return base.open(request, timeout)
        with patch.object(module, 'ROOT', self.root), \
             patch.object(module.getpass, 'getpass', side_effect=AssertionError('must retain pending claim')), \
             patch.object(module.urllib.request, 'build_opener', return_value=Recovery()):
            with self.assertRaises(OSError): module.join_profile(profile)
            module.join_profile(profile)
        self.assertEqual(enrollments, [{'token': 'a'*43, 'claim': pending['claim']}]*2)
        self.assertFalse((profile/'pending.json').exists())
        self.assertTrue((profile/'profile.json').is_file())


if __name__ == '__main__':
    unittest.main()
