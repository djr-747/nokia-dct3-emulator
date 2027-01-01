#!/usr/bin/env python3
"""Inspect public-release payloads without printing their contents.

Default: read the Git index, not the worktree. --worktree inspects a generated
preview before git add. Archives are inspected in memory and never extracted.
The policy's binary approvals pin exact bytes plus provenance/licence review;
they never bypass forbidden-content checks. This is one release gate, not a
claim that arbitrary secrets can be recognized automatically.
"""
import argparse
import bz2
import gzip
import hashlib
import io
import json
import lzma
from pathlib import Path, PurePosixPath
import re
import subprocess
import tarfile
import zipfile

MAX_FILE = 32 * 1024**2
MAX_EXPANDED = 256 * 1024**2
MAX_MEMBERS = 10000
MAX_DEPTH = 4
DENIED_ROOTS = {'firmware', 'flash', 're', 'ref', '.local', '.aws', '.git',
                '.evidence', '.codex', '.claude', '.planning'}
DENIED_SUFFIXES = {'.fls', '.mcu', '.ppm', '.pmm', '.rom', '.drom', '.snap', '.a00', '.lse',
                   '.pem', '.key', '.p12', '.pfx', '.sqlite', '.sqlite3',
                   '.d3sim', '.swsim', '.swiccfs', '.gcda', '.profraw'}
FIRMWARE_MARKERS = frozenset({
    'firmware/2100/NAM-2/v5.84/.gitkeep',
    'firmware/3210/NSE-8/v6.00/.gitkeep',
    'firmware/3310/NHM-5/v5.79/.gitkeep',
    'firmware/3315/NHM-5/nvram/.gitkeep',
    'firmware/3315/NHM-5/v5.79/.gitkeep',
    'firmware/3330/NHM-6/v4.50/.gitkeep',
    'firmware/3350/NHM-9/v5.22/.gitkeep',
    'firmware/3390/NPB-1/v7.16/.gitkeep',
    'firmware/3395/NPB-1BB/v4.03/.gitkeep',
    'firmware/3410/NHM-2/v5.46/.gitkeep',
    'firmware/3610/NAM-1/nvram/.gitkeep',
    'firmware/3610/NAM-1/v5.11/.gitkeep',
    'firmware/5110/NSE-1/v5.30/.gitkeep',
    'firmware/5110i/NSE-2/v5.53/.gitkeep',
    'firmware/5130/NSK-1/v5.30/.gitkeep',
    'firmware/5190/NSB-1/v6.71/.gitkeep',
    'firmware/5210/NSM-5/v5.40/.gitkeep',
    'firmware/5510/NPM-5/v3.50/.gitkeep',
    'firmware/5510/NPM-5/dsp/mu4/.gitkeep',
    'firmware/6090/NME-3/nvram/.gitkeep',
    'firmware/6090/NME-3/v5.13/.gitkeep',
    'firmware/6110/NSE-3/v5.48/.gitkeep',
    'firmware/6130/NSK-3/v5.61/.gitkeep',
    'firmware/6150/NSM-1/v5.23/.gitkeep',
    'firmware/6190/NSB-3/v6.13/.gitkeep',
    'firmware/6210/NPE-3/v5.56/.gitkeep',
    'firmware/6250/NHM-3/v5.00/.gitkeep',
    'firmware/7110/NSE-5/nvram/.gitkeep',
    'firmware/7110/NSE-5/v5.01/.gitkeep',
    'firmware/8210/NSM-3/v5.31/.gitkeep',
    'firmware/8250/NSM-3D/v6.02/.gitkeep',
    'firmware/8290/NSB-7/v5.22/.gitkeep',
    'firmware/8810/NSE-6/v6.02/.gitkeep',
    'firmware/8850/NSM-2/v5.31/.gitkeep',
    'firmware/8855/NSM-4/v5.13/.gitkeep',
    'firmware/8890/NSB-6/v12.16/.gitkeep',
    'firmware/bootrom/.gitkeep',
    'firmware/dsp/rom4/.gitkeep',
    'firmware/dsp/rom5/.gitkeep',
    'firmware/dsp/rom6/.gitkeep',
})
FIRMWARE_DIRECTORIES = frozenset(
    parent.as_posix() for name in FIRMWARE_MARKERS
    for parent in PurePosixPath(name).parents
)


def mu4_digests(root):
    """Read both denial lists from the local music firmware catalogue."""
    images = json.loads((root / 'tools/dsp/mu4_hashes.json').read_text())
    if not isinstance(images, dict) or not images:
        raise ValueError('missing MU4 firmware fingerprints')
    sha1, sha256 = set(), set()
    for name, image in images.items():
        if (not isinstance(image, dict)
                or not isinstance(image.get('sha1'), str)
                or not isinstance(image.get('sha256'), str)
                or not re.fullmatch('[0-9a-f]{40}', image['sha1'])
                or not re.fullmatch('[0-9a-f]{64}', image['sha256'])):
            raise ValueError('invalid MU4 firmware fingerprints for ' + name)
        sha1.add(image['sha1'])
        sha256.add(image['sha256'])
    return sha1, sha256


def check_empty_firmware_layout(root):
    firmware = root / 'firmware'
    if firmware.is_symlink() or (firmware.exists() and not firmware.is_dir()):
        raise ValueError('firmware layout must be a directory')
    for path in firmware.rglob('*'):
        name = path.relative_to(root).as_posix()
        if not path.is_symlink():
            if path.is_dir() and name in FIRMWARE_DIRECTORIES:
                continue
            if name in FIRMWARE_MARKERS and path.is_file() and path.stat().st_size == 0:
                continue
        raise ValueError('unexpected entry in empty firmware layout: ' + name)


def path_error(name):
    p = PurePosixPath(name)
    if p.is_absolute() or '..' in p.parts or '\\' in name:
        return 'unsafe path'
    # The emulator's flash-controller implementation is source, not a flash
    # image. Other flash paths (including archive members) stay forbidden.
    flash_driver = name.startswith('src/hw/flash/') and p.suffix in {'.c', '.h'}
    if any(part.lower() in DENIED_ROOTS and not (flash_driver and part.lower() == 'flash')
           for part in p.parts):
        return 'private directory'
    if p.suffix.lower() in DENIED_SUFFIXES or name.lower().endswith(('.pages.bin', '.pages.bin.lock')):
        return 'firmware, credential or runtime artifact'
    if p.name.lower() in {'creds.txt', '.env', 'credentials', 'id_rsa', 'id_ed25519',
                          'admin-token', 'directory-key', 'secret.hex'}:
        return 'credential artifact'
    if name.lower() == 'web/dct3.data':
        return 'firmware preload'
    return None


def byte_arrays(data):
    """Decode substantial literal C byte arrays for payload/provenance checks."""
    arrays = re.finditer(rb'\b(?:uint8_t|unsigned\s+char)\s+\w+\s*\[[^\]]*\]\s*=\s*\{([^{}]*)\}', data)
    for number, match in enumerate(arrays):
        body = re.sub(rb'/\*.*?\*/|//[^\n]*', b'', match[1], flags=re.S)
        tokens = re.findall(rb'0[xX]([0-9a-fA-F]{1,2})\b', body)
        if len(tokens) >= 512:
            yield number, bytes(int(token, 16) for token in tokens)


HEADER = re.compile(rb'V \d{1,2}\.\d{2}\r?\n\d{2}-\d{2}-\d{2}\r?\n')


def unsigned(data, offset):
    value = 0
    for shift in range(0, 35, 7):
        if offset >= len(data):
            raise ValueError('truncated wasm integer')
        byte = data[offset]
        offset += 1
        value |= (byte & 127) << shift
        if byte < 128 and value < 2**32:
            return value, offset
    raise ValueError('oversized wasm integer')


def data_segments(data):
    """Return file and memory offsets for bounded active wasm data segments.

    This intentionally rejects unsupported initialization forms. It is an
    artifact verifier for this build, not a general-purpose wasm loader.
    """
    if data[:8] != b'\0asm\x01\0\0\0':
        raise ValueError('not a wasm v1 module')
    cursor = 8
    result = []
    found = False
    while cursor < len(data):
        section = data[cursor]
        size, start = unsigned(data, cursor+1)
        end = start+size
        if end > len(data):
            raise ValueError('truncated wasm section')
        cursor = end
        if section != 11:
            continue
        if found:
            raise ValueError('duplicate wasm data section')
        found = True
        count, pos = unsigned(data, start)
        if count > 10000:
            raise ValueError('too many wasm data segments')
        for _ in range(count):
            mode, pos = unsigned(data, pos)
            if mode == 2:
                memory, pos = unsigned(data, pos)
                if memory != 0:
                    raise ValueError('unexpected wasm memory index')
            elif mode != 0:
                raise ValueError('unsupported passive wasm data segment')
            if data[pos] != 0x41:
                raise ValueError('unsupported wasm data offset expression')
            expression_start = pos+1
            address, pos = unsigned(data, expression_start)
            # i32.const uses signed LEB128. This verifier only accepts
            # nonnegative static offsets inside its bounded memory image.
            if data[pos-1] & 0x40:
                raise ValueError('negative wasm data offset')
            if data[pos] != 0x0b:
                raise ValueError('unterminated wasm offset expression')
            length, pos = unsigned(data, pos+1)
            if pos+length > end or address+length > MAX_FILE:
                raise ValueError('wasm data segment exceeds inspection bounds')
            result.append((address, pos, length))
            pos += length
        if pos != end:
            raise ValueError('trailing wasm data bytes')
    return result


def userdata_headers(data, arrays, approvals):
    segments = data_segments(data)
    memory = bytearray(max((address+length for address, _, length in segments), default=0))
    previous_end = 0
    for address, offset, length in sorted(segments):
        if address < previous_end:
            raise ValueError('overlapping wasm data segments')
        memory[address:address+length] = data[offset:offset+length]
        previous_end = address+length
    ranges = []
    for number, payload in arrays:
        key = f'src/models/eeprom_blobs.c!/c-byte-array-{number}'
        digest = hashlib.sha256(payload).hexdigest()
        approval = approvals.get(key, {})
        if (approval.get('sha256') != digest or
                approval.get('content_kind') != 'i2c-eeprom-userdata'):
            raise ValueError('unreviewed EEPROM userdata source')
        start = memory.find(payload)
        if start < 0:
            raise ValueError('complete reviewed userdata not found in wasm memory: '+key)
        ranges.append((start, start+len(payload), digest))
    records = []
    for match in HEADER.finditer(data):
        mapping = next(((address+match.start()-offset, length)
                        for address, offset, length in segments
                        if offset <= match.start() and match.end() <= offset+length), None)
        digest = next((digest for start, end, digest in ranges
                       if mapping and start <= mapping[0] and mapping[0]+len(match[0]) <= end), None)
        if digest is None:
            raise ValueError('firmware header outside complete reviewed userdata')
        records.append(dict(offset=match.start(), length=len(match[0]),
                            sha256=hashlib.sha256(match[0]).hexdigest(), userdata_sha256=digest))
    return records


class Inspector:
    def __init__(self, policy):
        self.known = set(policy.get('forbidden_sha1', [])) | set(policy.get('forbidden_sha256', []))
        self.approvals = policy.get('binary_approvals', {})
        self.emulator_layout = policy.get('empty_firmware_layout') is True
        self.errors = []
        self.expanded = 0
        self.members = 0
        self.userdata = {}

    def fail(self, name, reason):
        self.errors.append({'path': name, 'reason': reason})

    def inspect(self, name, data, depth=0, approved_container=False):
        self.members += 1
        self.expanded += len(data)
        if self.members > MAX_MEMBERS or self.expanded > MAX_EXPANDED:
            raise ValueError('inspection budget exceeded')
        if depth == 0 and self.emulator_layout and name in FIRMWARE_MARKERS and not data:
            return
        if reason := path_error(name):
            self.fail(name, reason)
        if len(data) > MAX_FILE:
            self.fail(name, 'file exceeds inspection limit')
            return
        digest = hashlib.sha256(data).hexdigest()
        approval = self.approvals.get(name, {})
        exact_approval = (approval.get('sha256') == digest and
            all(approval.get(field) for field in ('source', 'license', 'review')))
        reviewed_userdata = (exact_approval and
            approval.get('content_kind') == 'i2c-eeprom-userdata' and
            name.startswith('src/models/eeprom_blobs.c!/c-byte-array-'))
        if reviewed_userdata:
            self.userdata[int(name.rsplit('-', 1)[1])] = data
        if digest in self.known or hashlib.sha1(data).hexdigest() in self.known:
            self.fail(name, 'known firmware fingerprint')
        if re.search(rb'(?m)^-----BEGIN (?:[A-Z0-9]+ )*PRIVATE KEY-----\r?$', data):
            self.fail(name, 'private key content')
        if b'SQLite format 3\x00' in data:
            self.fail(name, 'database content')
        if re.search(rb'\b(?:AKIA|ASIA)[A-Z0-9]{16}\b', data):
            self.fail(name, 'AWS credential identifier')
        # Inspect individual matches: generated JS can be one long line.
        # Emscripten's virtual home is not a build-machine path; allowing its
        # whole line would also conceal a second, real private path.
        for match in re.finditer(rb"""/(?:home|Users)/[^\s"'<>`()[\]{};,\\]+""", data):
            if name == 'web/dct3.js' and match[0] == b'/'+b'home/'+b'web_user':
                continue
            self.fail(name, 'absolute host home path')
            break
        if re.search(rb'(?m)^\d{3,15}[ \t]+[\w.-]+[ \t]+[\w.-]+[ \t]+[a-fA-F0-9]{64}[ \t]*$', data):
            self.fail(name, 'usable device credential record')
        if re.fullmatch(rb'[a-fA-F0-9]{64}', data.strip()):
            self.fail(name, 'unclassified 32-byte hex secret/checksum payload')
        if len(data) <= 1024**2 and data.lstrip().startswith((b'{', b'[')):
            try:
                document = json.loads(data)
            except (ValueError, UnicodeDecodeError):
                document = None
            pending = [document]
            while pending:
                value = pending.pop()
                if isinstance(value, dict):
                    for key, item in value.items():
                        if (str(key).lower() in {'secret', 'device_secret', 'client_secret'} and
                                isinstance(item, str) and re.fullmatch(r'[a-fA-F0-9]{64}', item)):
                            self.fail(name, 'device secret in JSON content')
                        if isinstance(item, (dict, list)):
                            pending.append(item)
                elif isinstance(value, list):
                    pending.extend(item for item in value if isinstance(item, (dict, list)))
        # Compiled device userdata keeps its version text. Only the exact
        # independently rebuilt canonical web artifact can carry recorded
        # matches, each mapped to a complete reviewed I2C payload in wasm
        # initialized memory by the publisher. No generic binary exemption.
        reviewed_headers = {}
        if (exact_approval and name == 'web/dct3.wasm' and
                data.startswith(b'\0asm\x01\0\0\0') and
                approval.get('content_kind') == 'firmware-free-web-module'):
            try:
                # Recompute against the actual staged source payloads. A
                # hand-written list of header offsets cannot hide firmware.
                records = userdata_headers(data, sorted(self.userdata.items()), self.approvals)
                if records != approval.get('reviewed_userdata_headers', []):
                    raise ValueError('recorded userdata mapping differs')
            except (ValueError, IndexError):
                self.fail(name, 'WASM userdata mapping failed')
            else:
                for record in records:
                    reviewed_headers[(record.get('offset'), record.get('length'))] = record.get('sha256')
        unexpected_header = any(reviewed_headers.get((match.start(), len(match[0]))) !=
            hashlib.sha256(match[0]).hexdigest() for match in
            re.finditer(rb'V \d{1,2}\.\d{2}\r?\n\d{2}-\d{2}-\d{2}\r?\n', data))
        if (re.match(rb'V \d{1,2}\.\d{2}[\r\n]', data[0x1fc:]) or
                (not reviewed_userdata and unexpected_header)):
            self.fail(name, 'Nokia firmware header')
        if depth < MAX_DEPTH:
            # A dump encoded as C source is still a dump. Inspect substantial
            # byte-array initializers and require explicit provenance review;
            # do not classify every small opcode/CRC table as a firmware image.
            for number, decoded in byte_arrays(data):
                child = name+f'!/c-byte-array-{number}'
                self.inspect(child, decoded, depth+1)
        approved = approved_container or exact_approval
        stream = io.BytesIO(data)
        is_zip = zipfile.is_zipfile(stream)
        is_gzip = data.startswith(b'\x1f\x8b')
        is_xz = data.startswith(b'\xfd7zXZ\x00')
        is_bz2 = data.startswith(b'BZh')
        is_ar = data.startswith(b'!<arch>\n')
        is_tar = len(data) > 262 and data[257:262] == b'ustar'
        try:
            data.decode('utf-8')
            non_text = False
        except UnicodeDecodeError:
            non_text = True
        binary = non_text or b'\0' in data or is_zip or is_gzip or is_ar or is_xz or is_bz2
        if binary and not approved:
            self.fail(name, 'binary/archive lacks exact reviewed provenance')
        if data.startswith((b'\x28\xb5\x2f\xfd', b'7z\xbc\xaf\x27\x1c', b'Rar!')):
            self.fail(name, 'unsupported archive format')
            return
        if not (is_zip or is_gzip or is_ar or is_tar or is_xz or is_bz2):
            return
        if depth >= MAX_DEPTH:
            self.fail(name, 'archive nesting limit exceeded')
            return
        try:
            if is_zip:
                with zipfile.ZipFile(stream) as archive:
                    for entry in archive.infolist():
                        if entry.is_dir():
                            continue
                        child = name+'!/'+entry.filename
                        if reason := path_error(entry.filename):
                            self.fail(child, reason)
                        mode = entry.external_attr >> 16
                        if mode & 0o170000 == 0o120000:
                            self.fail(child, 'archive symlink')
                            continue
                        if entry.file_size > MAX_FILE:
                            self.fail(child, 'archive member exceeds inspection limit')
                            continue
                        self.inspect(child, archive.read(entry), depth+1, approved)
            elif is_gzip or is_xz or is_bz2:
                decoder = (gzip.GzipFile(fileobj=stream) if is_gzip else
                           lzma.LZMAFile(stream) if is_xz else bz2.BZ2File(stream))
                with decoder as archive:
                    payload = archive.read(MAX_FILE+1)
                self.inspect(name+'!/compressed-payload', payload, depth+1, approved)
            elif is_tar:
                with tarfile.open(fileobj=stream) as archive:
                    for entry in archive:
                        if entry.isdir():
                            continue
                        child = name+'!/'+entry.name
                        if reason := path_error(entry.name):
                            self.fail(child, reason)
                        if not entry.isfile():
                            self.fail(child, 'archive link or special file')
                            continue
                        if entry.size > MAX_FILE:
                            self.fail(child, 'archive member exceeds inspection limit')
                            continue
                        self.inspect(child, archive.extractfile(entry).read(MAX_FILE+1), depth+1, approved)
            else:
                offset = 8
                while offset < len(data):
                    header = data[offset:offset+60]
                    if len(header) != 60 or header[58:] != b'`\n':
                        raise ValueError('invalid ar header')
                    size = int(header[48:58].strip())
                    if size < 0 or offset+60+size > len(data):
                        raise ValueError('invalid ar member size')
                    member = header[:16].decode('ascii').strip().rstrip('/')
                    if not member or member.startswith(('/', '#1/')):
                        raise ValueError('unsupported ar name table')
                    if reason := path_error(member):
                        self.fail(name+'!/'+member, reason)
                    self.inspect(name+'!/'+member, data[offset+60:offset+60+size], depth+1, approved)
                    offset += 60+size+(size % 2)
        except (ValueError, OSError, EOFError, zipfile.BadZipFile, tarfile.TarError,
                lzma.LZMAError, RuntimeError) as error:
            self.fail(name, 'archive inspection failed: '+type(error).__name__)


def git(root, *args):
    return subprocess.check_output(['git', '-C', str(root), *args])


def scan(root, policy, worktree=False):
    inspector = Inspector(policy)
    if worktree:
        entries = ((str(p.relative_to(root)), p) for p in sorted(root.rglob('*'))
                   if '.git' not in p.relative_to(root).parts and (p.is_symlink() or not p.is_dir()))
        for name, path in entries:
            if path.is_symlink():
                inspector.fail(name, 'symlink requires explicit export resolution')
            elif path.stat().st_size > MAX_FILE:
                inspector.fail(name, 'file exceeds inspection limit')
            else:
                inspector.inspect(name, path.read_bytes())
    else:
        if Path(git(root, 'rev-parse', '--show-toplevel').decode().strip()).resolve() != root:
            raise ValueError('root is not its own Git checkout')
        for record in git(root, 'ls-files', '--stage', '-z').split(b'\0'):
            if not record:
                continue
            metadata, rawname = record.split(b'\t', 1)
            mode, oid, stage = metadata.decode().split()
            name = rawname.decode('utf-8', errors='strict')
            if stage != '0' or mode not in ('100644', '100755'):
                inspector.fail(name, 'non-regular or unresolved Git entry')
                continue
            if int(git(root, 'cat-file', '-s', oid)) > MAX_FILE:
                inspector.fail(name, 'Git blob exceeds inspection limit')
                continue
            inspector.inspect(name, git(root, 'cat-file', 'blob', oid))
        if inspector.members == 0 and not inspector.errors:
            inspector.fail('.', 'empty release index')
    return {'files_and_members': inspector.members, 'errors': inspector.errors}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path.cwd())
    parser.add_argument('--policy', type=Path, required=True)
    parser.add_argument('--worktree', action='store_true')
    args = parser.parse_args()
    try:
        root = args.root.resolve()
        if args.worktree:
            raw_policy = args.policy.read_bytes()
        else:
            # Policy and payload must describe the same staged release.
            policy_name = args.policy.resolve().relative_to(root).as_posix()
            raw_policy = git(root, 'show', ':'+policy_name)
        report = scan(root, json.loads(raw_policy), args.worktree)
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        parser.exit(1, 'release inspection failed: '+type(error).__name__+'\n')
    print(json.dumps(report, indent=2))
    raise SystemExit(bool(report['errors']))


if __name__ == '__main__':
    main()
