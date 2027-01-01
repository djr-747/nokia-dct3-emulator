"""Exercise actual payloads and Git blobs, rather than filename-only policy."""
import gzip
import hashlib
import importlib.util
import io
import json
import lzma
from pathlib import Path
import subprocess
import tarfile
import tempfile
import unittest
import zipfile

spec = importlib.util.spec_from_file_location('check_public_release',
    Path(__file__).resolve().parents[1]/'tools/check_public_release.py')
release = importlib.util.module_from_spec(spec)
spec.loader.exec_module(release)


def approval(name, data):
    return {'binary_approvals': {name: dict(sha256=hashlib.sha256(data).hexdigest(),
        source='generated test data', license='CC0-1.0', review='test fixture')}}


def wasm_length(value):
    encoded = bytearray()
    while value >= 128:
        encoded.append((value & 127) | 128)
        value >>= 7
    return bytes(encoded)+bytes([value])


class ContentTests(unittest.TestCase):
    def test_only_empty_emulator_firmware_markers_are_allowed(self):
        marker = 'firmware/dsp/rom6/.gitkeep'
        emulator = {'empty_firmware_layout': True}
        check = release.Inspector(emulator)
        check.inspect(marker, b'')
        check.inspect('firmware/bootrom/.gitkeep', b'')
        check.inspect('firmware/dsp/rom5/.gitkeep', b'')
        music = 'firmware/5510/NPM-5/dsp/mu4/.gitkeep'
        check.inspect(music, b'')
        npb1bb = 'firmware/3395/NPB-1BB/v4.03/.gitkeep'
        check.inspect(npb1bb, b'')
        nme3 = 'firmware/6090/NME-3/v5.13/.gitkeep'
        d601 = 'firmware/6090/NME-3/nvram/.gitkeep'
        check.inspect(nme3, b'')
        check.inspect(d601, b'')
        self.assertEqual(check.errors, [])
        for policy, name, data in (
            ({}, marker, b''),
            (emulator, marker, b'renamed payload'),
            (emulator, music, b'payload'),
            (emulator, npb1bb, b'payload'),
            (emulator, nme3, b'payload'),
            (emulator, d601, b'payload'),
            (emulator, 'firmware/6090/NME-3/nvram/board.bin', b''),
            (emulator, 'firmware/3395/NPB-1BB/v4.03/handset.fls', b''),
            (emulator, 'firmware/5510/NPM-5/dsp/mu4/ResidentBoot.bin', b''),
            (emulator, 'firmware/bootrom/.gitkeep', bytes(256)),
            (emulator, 'firmware/bootrom/bootrom.bin', bytes(256)),
            (emulator, 'firmware/dsp/rom5/.gitkeep', b'payload'),
            (emulator, 'firmware/dsp/rom5/drom.txt', b''),
            (emulator, 'firmware/dsp/rom5/program.be16', b''),
            (emulator, 'firmware/dsp/rom6/program.be16', b''),
            (emulator, 'firmware/custom/.gitkeep', b''),
        ):
            with self.subTest(name=name, policy=policy, data=data):
                check = release.Inspector(policy)
                check.inspect(name, data)
                self.assertTrue(check.errors)

    def test_firmware_free_worktree_rejects_images_and_symlinks(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            marker = root / 'firmware/dsp/rom6/.gitkeep'
            marker.parent.mkdir(parents=True)
            marker.touch()
            release.check_empty_firmware_layout(root)
            image = marker.with_name('drom.txt')
            image.write_text('local image')
            with self.assertRaisesRegex(ValueError, 'drom.txt'):
                release.check_empty_firmware_layout(root)
            image.unlink()
            marker.unlink()
            marker.symlink_to(root / 'missing')
            with self.assertRaisesRegex(ValueError, 'gitkeep'):
                release.check_empty_firmware_layout(root)

    def test_virtual_web_home_cannot_hide_a_private_path_on_same_line(self):
        virtual = b'/'+b'home/'+b'web_user'
        private = b'/'+b'home/'+b'operator/private-project'
        check = release.Inspector({})
        check.inspect('web/dct3.js', b'const home="'+virtual+b'";')
        self.assertEqual(check.errors, [])
        for name, data in [('web/dct3.js', b'home="'+virtual+b'"; leaked="'+private+b'";'),
                           ('settings.txt', virtual),
                           ('web/dct3.js', virtual+b'/private')]:
            check = release.Inspector({})
            check.inspect(name, data)
            self.assertTrue(any(e['reason'] == 'absolute host home path' for e in check.errors))

    def test_rebuilt_web_userdata_header_exception_is_exact_and_narrow(self):
        header = b'V 01.23\n01-02-03\n'
        payload = b'\0'*512+header+b'\0'*16
        body = b'\x01\x00\x41\x80\x08\x0b'+wasm_length(len(payload))+payload
        data = b'\0asm\x01\0\0\0\x0b'+wasm_length(len(body))+body
        policy = approval('web/dct3.wasm', data)
        artifact = policy['binary_approvals']['web/dct3.wasm']
        child = 'src/models/eeprom_blobs.c!/c-byte-array-0'
        policy['binary_approvals'][child] = dict(
            sha256=hashlib.sha256(payload).hexdigest(), source='test', license='test', review='test',
            content_kind='i2c-eeprom-userdata')
        artifact.update(content_kind='firmware-free-web-module', reviewed_userdata_headers=
                        release.userdata_headers(data, [(0, payload)], policy['binary_approvals']))
        check = release.Inspector(policy)
        check.inspect(child, payload)
        check.inspect('web/dct3.wasm', data)
        self.assertEqual(check.errors, [])
        missing_source = release.Inspector(policy)
        missing_source.inspect('web/dct3.wasm', data)
        self.assertTrue(any(e['reason'] == 'WASM userdata mapping failed'
                            for e in missing_source.errors))
        for name, payload in [('other.wasm', data), ('web/dct3.wasm', data+b'changed')]:
            check = release.Inspector(policy)
            check.inspect(name, payload)
            self.assertTrue(any(e['reason'] == 'Nokia firmware header' for e in check.errors))
        # Even an exact artifact approval and plausible forged record cannot
        # bless a version header outside the actual complete staged userdata.
        forged = data+b'\0'+wasm_length(len(header))+header
        original_digest = artifact['sha256']
        artifact['sha256'] = hashlib.sha256(forged).hexdigest()
        artifact['reviewed_userdata_headers'].append(dict(offset=len(forged)-len(header),
            length=len(header), sha256=hashlib.sha256(header).hexdigest(),
            userdata_sha256=hashlib.sha256(payload).hexdigest()))
        check = release.Inspector(policy)
        check.inspect(child, payload)
        check.inspect('web/dct3.wasm', forged)
        self.assertTrue(any(e['reason'] == 'WASM userdata mapping failed' for e in check.errors))
        artifact['sha256'] = original_digest
        artifact['reviewed_userdata_headers'].pop()
        artifact['reviewed_userdata_headers'][0]['offset'] = 9
        check = release.Inspector(policy)
        check.inspect(child, payload)
        check.inspect('web/dct3.wasm', data)
        self.assertTrue(any(e['reason'] == 'Nokia firmware header' for e in check.errors))

    def test_enrollment_operator_keys_are_forbidden_even_as_text(self):
        for name in ('operator/admin-token', 'config/directory-key', 'client/secret.hex'):
            self.assertEqual(release.path_error(name), 'credential artifact')

    def test_reviewed_i2c_userdata_is_retained_with_exact_payload_pins(self):
        root = Path(__file__).resolve().parents[1]
        if not (root/'src/models/eeprom_blobs.c').is_file():
            self.skipTest('emulator userdata templates are absent from the relay repository')
        source = (root/'src/models/eeprom_blobs.c').read_bytes()
        policy_path = root/'.public-release-policy.json'
        policy = (json.loads(policy_path.read_text()) if policy_path.exists() else
                  {'binary_approvals': json.loads(
                      (root/'tools/publish/reviewed-assets-emulator.json').read_text())})
        check = release.Inspector(policy)
        check.inspect('src/models/eeprom_blobs.c', source)
        self.assertEqual(check.errors, [])
        number, data = next(release.byte_arrays(source))
        child = 'src/models/eeprom_blobs.c!/c-byte-array-'+str(number)
        check = release.Inspector(policy)
        check.inspect(child, bytes([data[0] ^ 1])+data[1:])
        self.assertTrue(any('provenance' in e['reason'] for e in check.errors))
        check = release.Inspector(dict(policy, forbidden_sha1=[hashlib.sha1(data).hexdigest()]))
        check.inspect(child, data)
        self.assertTrue(any(e['reason'] == 'known firmware fingerprint' for e in check.errors))

    def test_renamed_raw_and_json_device_secrets_are_rejected(self):
        for name, data in [('innocent.txt', b'a'*64+b'\n'),
                           ('settings.json', json.dumps({'profile': {'device_secret':'b'*64}}).encode())]:
            check = release.Inspector({})
            check.inspect(name, data)
            self.assertTrue(check.errors)

    def test_flash_controller_source_is_not_a_firmware_image_path(self):
        self.assertIsNone(release.path_error('src/hw/flash/flash.c'))
        self.assertIsNone(release.path_error('src/hw/flash/flash.h'))
        for name in ('flash/image.txt', 'firmware/image.c', 'src/hw/flash/program.bin',
                     'sim/test.D3SIM', 'data/card.swiccfs', 'downloads/profile.swsim',
                     'audio/song.LSE', 'tools/disk.A00', 'a.pages.bin', 'a.pages.BIN.lock'):
            self.assertIsNotNone(release.path_error(name))

    def test_private_key_after_header_window(self):
        check = release.Inspector({})
        check.inspect('ordinary.txt', b'\n'*2048+b'-----BEGIN RSA PRIVATE KEY-----')
        self.assertTrue(any(e['reason'] == 'private key content' for e in check.errors))

    def test_renamed_known_text_firmware(self):
        data = b'B000: 1234 5678\n'
        check = release.Inspector({'forbidden_sha1': [hashlib.sha1(data).hexdigest()]})
        check.inspect('source.txt', data)
        self.assertEqual(check.errors[0]['reason'], 'known firmware fingerprint')

    def test_c_encoded_firmware_is_inspected_as_payload(self):
        data = b'\0'*0x1fc+b'V 05.79\n'
        source = b'const uint8_t ordinary[] = {'+b','.join(f'0x{x:02x}'.encode() for x in data)+b'};'
        check = release.Inspector({})
        check.inspect('source.c', source)
        self.assertTrue(any(e['reason'] == 'Nokia firmware header' for e in check.errors))
        self.assertTrue(any('provenance' in e['reason'] for e in check.errors))

    def test_nested_approved_archive_cannot_hide_firmware(self):
        firmware = b'\0'*0x1fc+b'V 05.79\n'
        stream = io.BytesIO()
        with zipfile.ZipFile(stream, 'w') as archive:
            archive.writestr('ordinary.txt', gzip.compress(firmware))
        data = stream.getvalue()
        check = release.Inspector(approval('assets.zip', data))
        check.inspect('assets.zip', data)
        self.assertTrue(any(e['reason'] == 'Nokia firmware header' for e in check.errors))

    def test_archive_traversal_absolute_and_symlink(self):
        stream = io.BytesIO()
        with zipfile.ZipFile(stream, 'w') as archive:
            archive.writestr('../outside', 'text')
            archive.writestr('/absolute', 'text')
            link = zipfile.ZipInfo('link')
            link.create_system = 3
            link.external_attr = 0o120777 << 16
            archive.writestr(link, 'target')
        data = stream.getvalue()
        check = release.Inspector(approval('data.zip', data))
        check.inspect('data.zip', data)
        self.assertEqual(sum(e['reason'] == 'unsafe path' for e in check.errors), 3)
        self.assertTrue(any(e['reason'] == 'archive symlink' for e in check.errors))

    def test_tar_special_file_is_not_extracted(self):
        stream = io.BytesIO()
        with tarfile.open(fileobj=stream, mode='w') as archive:
            entry = tarfile.TarInfo('link')
            entry.type = tarfile.SYMTYPE
            entry.linkname = '/etc/passwd'
            archive.addfile(entry)
        data = stream.getvalue()
        check = release.Inspector(approval('data.tar', data))
        check.inspect('data.tar', data)
        self.assertTrue(any(e['reason'] == 'archive link or special file' for e in check.errors))

    def test_xz_content_and_malformed_archives(self):
        data = lzma.compress(b'\0'*0x1fc+b'V 05.79\n')
        check = release.Inspector(approval('data.xz', data))
        check.inspect('data.xz', data)
        self.assertTrue(any(e['reason'] == 'Nokia firmware header' for e in check.errors))
        check = release.Inspector({})
        check.inspect('broken.xz', b'\xfd7zXZ\x00garbage')
        self.assertTrue(any(e['reason'].startswith('archive inspection failed') for e in check.errors))

    def test_ar_container_cannot_hide_compressed_database(self):
        payload = lzma.compress(b'SQLite format 3\0private')
        header = (b'data.tar.xz/'.ljust(16) + b'0'.ljust(12) + b'0'.ljust(6) +
                  b'0'.ljust(6) + b'100644'.ljust(8) + str(len(payload)).encode().ljust(10) + b'`\n')
        data = b'!<arch>\n'+header+payload+(b'\n' if len(payload) % 2 else b'')
        check = release.Inspector(approval('package.deb', data))
        check.inspect('package.deb', data)
        self.assertTrue(any(e['reason'] == 'database content' for e in check.errors))

    def test_non_utf8_binary_needs_review_even_without_nuls(self):
        check = release.Inspector({})
        check.inspect('ordinary.txt', b'\xff\xfeexample')
        self.assertTrue(any('provenance' in e['reason'] for e in check.errors))

    def test_cli_uses_staged_policy_not_worktree_replacement(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            subprocess.run(['git', 'init', '-q', directory], check=True)
            payload = b'textual firmware fingerprint\n'
            (root/'source.txt').write_bytes(payload)
            policy = root/'policy.json'
            policy.write_text(json.dumps({'forbidden_sha256': [hashlib.sha256(payload).hexdigest()]}))
            subprocess.run(['git', '-C', directory, 'add', '.'], check=True)
            policy.write_text('{}')
            result = subprocess.run(['python3', release.__file__, '--root', directory,
                '--policy', str(policy)], capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('known firmware fingerprint', result.stdout)

    def test_empty_git_index_is_not_release_clearance(self):
        with tempfile.TemporaryDirectory() as directory:
            subprocess.run(['git', 'init', '-q', directory], check=True)
            self.assertTrue(release.scan(Path(directory), {})['errors'])

    def test_binary_approval_requires_exact_bytes_and_provenance(self):
        data = b'\0example'
        for policy in ({}, approval('asset.bin', data+b'changed'),
                       {'binary_approvals': {'asset.bin': {'sha256': hashlib.sha256(data).hexdigest()}}}):
            check = release.Inspector(policy)
            check.inspect('asset.bin', data)
            self.assertTrue(check.errors)
        check = release.Inspector(approval('asset.bin', data))
        check.inspect('asset.bin', data)
        self.assertEqual(check.errors, [])

    def test_actual_index_is_checked_instead_of_clean_worktree(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            def git(*args):
                subprocess.run(['git', '-C', directory, *args], check=True, capture_output=True)
            git('init', '-q')
            file = root/'readme.txt'
            file.write_text('-----BEGIN PRIVATE KEY-----\n')
            git('add', 'readme.txt')
            file.write_text('clean worktree replacement\n')
            self.assertTrue(release.scan(root, {})['errors'])
            self.assertEqual(release.scan(root, {}, worktree=True)['errors'], [])

    def test_symlink_directory_and_gitlink_fail_closed(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root/'alias').symlink_to('/tmp', target_is_directory=True)
            self.assertTrue(release.scan(root, {}, worktree=True)['errors'])

    def test_compressed_expansion_is_bounded(self):
        previous = release.MAX_FILE
        try:
            release.MAX_FILE = 128
            data = gzip.compress(b'x'*4096)
            check = release.Inspector(approval('compressed.gz', data))
            check.inspect('compressed.gz', data)
            self.assertTrue(any(e['reason'] == 'file exceeds inspection limit' for e in check.errors))
        finally:
            release.MAX_FILE = previous


if __name__ == '__main__':
    unittest.main()
