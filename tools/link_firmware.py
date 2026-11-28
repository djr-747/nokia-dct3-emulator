"""Install missing default handset inputs from an invited, pinned private pack."""
from __future__ import annotations

import hashlib
from http.client import HTTPException
import io
import json
import os
from pathlib import Path
import secrets
import tarfile
import urllib.parse
import urllib.request

from package_link_firmware import IMAGES, MANIFEST_PATH, SUMS_PATH

ARCHIVE_SHA256 = 'a797ef07ac0652c549c230338eaa4029ad99757fc28bd8d1a6d2c40cd0448292'
ARCHIVE_BYTES = 1_992_681
MAX_MEMBER_BYTES = 8 * 1024 * 1024
MAX_TOTAL_BYTES = 16 * 1024 * 1024


class FirmwareError(ValueError):
    pass


def missing_images(root: Path) -> list[str]:
    return [name for name in IMAGES if not (root / name).is_file()]


def checked_pack(raw: bytes) -> dict[str, bytes]:
    if len(raw) != ARCHIVE_BYTES or hashlib.sha256(raw).hexdigest() != ARCHIVE_SHA256:
        raise FirmwareError('Firmware download failed its pinned size/checksum check')
    allowed = set(IMAGES) | {MANIFEST_PATH, SUMS_PATH}
    files = {}
    total = 0
    try:
        with tarfile.open(fileobj=io.BytesIO(raw), mode='r:gz') as archive:
            for entry in archive:
                if (entry.name not in allowed or entry.name in files or not entry.isfile() or
                        not 0 < entry.size <= MAX_MEMBER_BYTES):
                    raise FirmwareError('Firmware archive contains an unexpected entry')
                total += entry.size
                if total > MAX_TOTAL_BYTES:
                    raise FirmwareError('Firmware archive exceeds its unpacked size limit')
                source = archive.extractfile(entry)
                if source is None:
                    raise FirmwareError('Firmware archive is incomplete')
                data = source.read(entry.size + 1)
                if len(data) != entry.size:
                    raise FirmwareError('Firmware archive is incomplete')
                if entry.name in IMAGES and hashlib.sha256(data).hexdigest() != IMAGES[entry.name]:
                    raise FirmwareError('Firmware image failed its pinned checksum check')
                files[entry.name] = data
        if set(files) != allowed:
            raise FirmwareError('Firmware archive is incomplete')
        manifest = json.loads(files[MANIFEST_PATH])
        expected = [{'path': name, 'sha256': digest, 'bytes': len(files[name])}
                    for name, digest in IMAGES.items()]
        sums = ''.join(f'{digest}  {name}\n' for name, digest in IMAGES.items()).encode()
        if (not isinstance(manifest, dict) or manifest.get('schema') != 1 or
                manifest.get('images') != expected or files[SUMS_PATH] != sums):
            raise FirmwareError('Firmware archive manifest does not match the pinned images')
    except (tarfile.TarError, EOFError, json.JSONDecodeError, UnicodeDecodeError) as error:
        raise FirmwareError('Firmware archive is invalid') from error
    return files


def _parent(root_fd: int, name: str) -> int:
    fd = os.dup(root_fd)
    try:
        for component in Path(name).parts[:-1]:
            try:
                os.mkdir(component, mode=0o700, dir_fd=fd)
                os.fsync(fd)
            except FileExistsError:
                pass
            child = os.open(component, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW, dir_fd=fd)
            os.close(fd)
            fd = child
        return fd
    except BaseException:
        os.close(fd)
        raise


def install_pack(root: Path, raw: bytes) -> list[str]:
    files = checked_pack(raw)  # Validate the whole pack before publishing any file.
    installed = []
    root_fd = os.open(root.resolve(), os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        for name, data in files.items():
            if os.path.lexists(root / name):
                continue  # In particular, preserve existing MCU flash/NVRAM.
            parent = _parent(root_fd, name)
            temporary = '.join-firmware-' + secrets.token_hex(12)
            created = False
            try:
                fd = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW,
                             0o600, dir_fd=parent)
                created = True
                with os.fdopen(fd, 'wb') as output:
                    output.write(data)
                    output.flush()
                    os.fsync(output.fileno())
                try:
                    os.link(temporary, Path(name).name, src_dir_fd=parent,
                            dst_dir_fd=parent, follow_symlinks=False)
                    installed.append(name)
                    os.fsync(parent)
                except FileExistsError:
                    pass  # Another setup may have completed this file; never replace it.
            finally:
                if created:
                    try:
                        os.unlink(temporary, dir_fd=parent)
                    except FileNotFoundError:
                        pass
                os.close(parent)
    except OSError as error:
        raise FirmwareError('Cannot safely install firmware in this checkout; existing files were preserved') from error
    finally:
        os.close(root_fd)
    if missing_images(root):
        raise FirmwareError('An existing firmware path needs attention; no existing file was replaced')
    return installed


def _read(opener, request, maximum: int, timeout: int) -> bytes:
    try:
        with opener.open(request, timeout=timeout) as response:
            return response.read(maximum)
    except (OSError, HTTPException) as error:
        raise FirmwareError('Firmware setup could not be completed; retry the same profile') from error


def ensure_firmware(root: Path, enrollment_endpoint: str, token: str, opener) -> list[str]:
    if not missing_images(root):
        return []
    print('Downloading the default 3310/5110 firmware inputs…', flush=True)
    endpoint = enrollment_endpoint.removesuffix('/enroll') + '/invitation'
    request = urllib.request.Request(endpoint, data=json.dumps({'token': token}).encode(),
                                     headers={'Content-Type': 'application/json'}, method='POST')
    metadata = _read(opener, request, 8193, 15)
    if len(metadata) > 8192:
        raise FirmwareError('Firmware download information is too large')
    try:
        pack = json.loads(metadata)['firmware']
        if pack is None:
            print('This service does not distribute firmware. Supply your own handset/DSP images before launching.', flush=True)
            return []
        if (not isinstance(pack, dict) or pack.get('sha256') != ARCHIVE_SHA256 or
                type(pack.get('bytes')) is not int or pack['bytes'] != ARCHIVE_BYTES):
            raise FirmwareError('The invitation does not offer the expected firmware pack')
        address = urllib.parse.urlsplit(pack['url'])
        host = address.hostname or ''
        if (address.scheme != 'https' or address.username or address.password or address.fragment or
                address.port not in (None, 443) or
                not (host == 's3.eu-west-2.amazonaws.com' or host.endswith('.s3.eu-west-2.amazonaws.com'))):
            raise FirmwareError('The firmware download address is not a trusted HTTPS storage address')
    except (KeyError, TypeError, AttributeError, json.JSONDecodeError, ValueError) as error:
        if isinstance(error, FirmwareError):
            raise
        raise FirmwareError('The invitation did not provide valid firmware download information') from error
    raw = _read(opener, pack['url'], ARCHIVE_BYTES + 1, 60)
    installed = install_pack(root, raw)
    print(f'Firmware ready ({len(installed)} files installed; existing files kept).', flush=True)
    return installed
