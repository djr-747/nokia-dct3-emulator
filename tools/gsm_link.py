#!/usr/bin/env python3
"""Join an invited Internet handset and launch with its private local profile."""
import argparse
import fcntl
import getpass
import hashlib
import json
import os
from pathlib import Path
import re
import secrets
import stat
import sys
import tempfile
import urllib.error
import urllib.parse
import urllib.request

from link_firmware import FirmwareError, ensure_firmware

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PROFILE = ROOT / '.local/internet-link/cloud'
TOKEN = re.compile(r'[A-Za-z0-9_-]{43}\Z')
IDENTIFIER = re.compile(r'[A-Za-z0-9_-]{16,64}\Z')


class SetupError(ValueError):
    pass


class PrivateArgumentParser(argparse.ArgumentParser):
    def error(self, message):
        self.print_usage(sys.stderr)
        self.exit(2, 'Invalid arguments. Use join and paste the invitation at its hidden prompt.\n')


def private(path, directory=False):
    info = path.lstat()
    correct_type = stat.S_ISDIR(info.st_mode) if directory else stat.S_ISREG(info.st_mode)
    if not correct_type or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise SetupError('Profile files and directory must be private and owned by you')


def atomic_write(path, data):
    fd, temporary = tempfile.mkstemp(prefix='.join-', dir=path.parent)
    try:
        with os.fdopen(fd, 'wb') as target:
            target.write(data)
            target.flush()
            os.fsync(target.fileno())
        os.replace(temporary, path)
        parent = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(parent)
        finally:
            os.close(parent)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def read_json(path):
    private(path)
    if path.stat().st_size > 8192:
        raise SetupError('Oversize profile')
    return json.loads(path.read_text())


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        raise SetupError('Enrollment redirects are refused')


def invitation(value):
    url = urllib.parse.urlsplit(value.strip())
    if url.scheme != 'https' or not url.hostname or url.username or url.password or url.query:
        raise SetupError('A complete HTTPS invitation link is required')
    if url.path not in ('/link', '/link/'):
        raise SetupError('Unrecognized invitation link')
    try:
        values = urllib.parse.parse_qs(url.fragment, strict_parsing=True)
    except ValueError:
        raise SetupError('Invalid invitation link') from None
    tokens = values.get('invite', [])
    if len(tokens) != 1 or not TOKEN.fullmatch(tokens[0]):
        raise SetupError('Invalid invitation link')
    return urllib.parse.urlunsplit(('https', url.netloc, '/link/api/enroll', '', '')), tokens[0]


def join_profile(path):
    path.mkdir(parents=True, exist_ok=True, mode=0o700)
    private(path, directory=True)
    if (path / 'profile.json').exists():
        raise SetupError('This profile is already joined; choose a different --profile directory')
    pending = path / 'pending.json'
    if pending.exists():
        request = read_json(pending)
        endpoint, token = invitation(request['invitation'])
    else:
        value = getpass.getpass('Paste pairing/invitation link (hidden): ')
        endpoint, token = invitation(value)
        request = {'invitation': value, 'claim': secrets.token_urlsafe(32)}
        # Retain the claimant nonce until a successful reply is durably stored.
        atomic_write(pending, json.dumps(request).encode())
    if not TOKEN.fullmatch(request['claim']):
        raise SetupError('Invalid pending enrollment')
    opener = urllib.request.build_opener(NoRedirect())
    # Preview/download never redeems the invite. A lost enrollment response
    # still retries the same claimant after the installed images are present.
    ensure_firmware(ROOT, endpoint, token, opener)
    payload = json.dumps({'token': token, 'claim': request['claim']}).encode()
    req = urllib.request.Request(endpoint, data=payload, headers={'Content-Type': 'application/json'}, method='POST')
    with opener.open(req, timeout=15) as response:
        raw = response.read(8193)
    if len(raw) > 8192:
        raise SetupError('Oversize enrollment response')
    result = json.loads(raw)
    for field in ('deviceId', 'credentialId'):
        if not isinstance(result.get(field), str) or not IDENTIFIER.fullmatch(result[field]):
            raise SetupError('Invalid assigned identity')
    if not re.fullmatch(r'[0-9a-f]{64}', result.get('secret', '')):
        raise SetupError('Invalid assigned secret')
    relay = result['relay']
    if (not re.fullmatch(r'[A-Za-z0-9.-]{1,253}', relay.get('host', '')) or
            not re.fullmatch(r'[A-Za-z0-9.-]{1,253}', relay.get('sni', '')) or
            not isinstance(relay.get('port'), int) or not 1 <= relay['port'] <= 65535):
        raise SetupError('Invalid relay address')
    atomic_write(path / 'secret.hex', (result.pop('secret') + '\n').encode())
    atomic_write(path / 'profile.json', (json.dumps(result, indent=2) + '\n').encode())
    pending.unlink()
    print(f"Joined as extension {result['extension']}. Profile: {path}")


def launch_environment(path, inherited):
    private(path, directory=True)
    profile = read_json(path / 'profile.json')
    identity = ('GSM_LINK_DEVICE_ID', 'GSM_LINK_CRED_ID', 'GSM_LINK_SECRET_FILE')
    supplied = [name in inherited for name in identity]
    if any(supplied) and not all(supplied):
        raise SetupError('Identity overrides require device ID, credential ID and secret file together')
    private(path / 'secret.hex')
    defaults = {
        'GSM_LINK': '1', 'DSP54_COSIM': '1',
        'GSM_LINK_HOST': profile['relay']['host'], 'GSM_LINK_PORT': str(profile['relay']['port']),
        'GSM_LINK_SNI': profile['relay']['sni'], 'GSM_LINK_DEVICE_ID': profile['deviceId'],
        'GSM_LINK_CRED_ID': profile['credentialId'], 'GSM_LINK_SECRET_FILE': str(path / 'secret.hex'),
    }
    # Serialize launches so epochs survive process restart without entering the
    # firmware/snapshot. This also refuses a second launch of the same profile.
    lock_path = path / 'launch.lock'
    fd = os.open(lock_path, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
    lock = os.fdopen(fd, 'r+')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        raise SetupError('This profile is already running') from None
    epoch_path = path / 'epoch.json'
    epoch = read_json(epoch_path)['epoch'] if epoch_path.exists() else 0
    if type(epoch) is not int or epoch < 0 or epoch >= 2**63 - 1:
        lock.close()
        raise SetupError('Invalid profile epoch')
    defaults['GSM_LINK_EPOCH'] = str(epoch + 1)
    atomic_write(epoch_path, json.dumps({'epoch': epoch + 1}).encode())
    env = {**defaults, **inherited}
    # Keep SMS facts across cold boots and snapshots. Full identity overrides
    # must select their own journal; credential rotation retains the device's
    # journal. The worker validates ownership and the stored device identity.
    device_key = hashlib.sha256(env['GSM_LINK_DEVICE_ID'].encode()).hexdigest()
    env.setdefault('GSM_LINK_SMS_DB', str(path / f'sms-{device_key}.sqlite3'))
    # Pass only a nonsecret lock descriptor through exec to retain exclusivity.
    os.set_inheritable(lock.fileno(), True)
    return env, lock


def main():
    parser = PrivateArgumentParser(description=__doc__)
    parser.add_argument('--profile', type=Path, default=DEFAULT_PROFILE)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('join')
    run = commands.add_parser('run')
    run.add_argument('model', nargs='?', default='3310')
    run.add_argument('scenario', nargs='?', default='gui')
    args = parser.parse_args()
    path = args.profile.expanduser().absolute()
    try:
        if args.command == 'join':
            path.mkdir(parents=True, exist_ok=True, mode=0o700)
            private(path, directory=True)
            fd = os.open(path / 'enroll.lock', os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
            with os.fdopen(fd, 'r+') as enrollment_lock:
                try:
                    fcntl.flock(enrollment_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    raise SetupError('This profile is already being enrolled') from None
                join_profile(path)
        else:
            env, lock = launch_environment(path, os.environ)
            os.execve(ROOT / 'run', [str(ROOT / 'run'), args.model, args.scenario], env)
    except urllib.error.HTTPError as error:
        print(f'Enrollment refused (HTTP {error.code}); no credentials were printed. Retry the same profile after the administrator checks it.', file=sys.stderr)
        return 1
    except (ValueError, KeyError, TypeError, OSError) as error:
        # Network errors may contain full URLs. Only local validation messages
        # are safe to print; never emit a request/response or pending invitation.
        message = str(error) if isinstance(error, (SetupError, FirmwareError)) else 'Check connectivity and the private profile files, then retry.'
        print(f'Link setup failed: {message}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
