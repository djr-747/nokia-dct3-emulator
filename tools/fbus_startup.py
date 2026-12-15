#!/usr/bin/env python3
"""Verify the stock launcher's FBUS service on a private serial pair."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import pty
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import termios
import time

from fbus_identify import ACK, Client, Wire, check, serial_setup

# Independent acceptance fixtures, never supplied to the serial decoder.
# The SHA-256 inputs are 15 ASCII digits including the IMEI check digit.
# NPM-5 uses its provisioned test identity. NHM-5 retains the identity
# in the pinned factory-reset EEPROM, not the provisioning fallback.
EXPECTED = {
    '5510': ('03.50', '11-02-02', 'NPM-5',
             '2a3fdf488da4909be2e8a0f1f5e01d48227a590bb90725bd0c68df655bb6769d'),
    '3310': ('05.79', '11-11-02', 'NHM-5',
             '6a341b8787afbeb4f1da760461939e4779a052bd5ef5fe69e369019d72de7fe0'),
}


def verify(model, result):
    version, date, product, digest = EXPECTED[model]
    check(result['model'] == model, 'wrong handset model')
    check((result['version'], result['date'], result['product']) == (version, date, product),
          'unexpected firmware release or product type')
    check(hashlib.sha256(result['imei'].encode('ascii')).hexdigest() == digest,
          'unexpected persistent identity')


def wait_mu4_rejoin(client):
    """Observe the phone's reply to U301 after the last service request."""
    end = time.monotonic() + 15
    acked = False
    while True:
        frame = client.next_frame(end, include_mu4=True)
        if frame.raw[1] != 0x28:
            # The phone may send SIM/network updates to the PC in the gap.
            check(frame.kind not in (ACK, 0xd2, 0x40), 'unexpected service reply')
            continue
        if not acked:
            check(frame.kind == ACK and frame.body in (b'\xd0\0', b'\xd0\x80'),
                  'missing MU4 registration ACK')
            acked = True
            continue
        check(frame.kind == 0xd0 and len(frame.body) == 3 and frame.body[:2] == b'\x05\x01',
              'missing MU4 registration response')
        client.wire.log('mu4_rejoined')
        return frame.body[2] & 7


def verify_mu4(trace, boots, rejoined=None):
    """After the run, check the board side that the PC cannot hear."""
    sessions = trace.split(b'[fbus-bridge] warm reboot, UART retained')
    check(len(sessions) == boots, 'wrong MU4 boot count')
    for boot, session in enumerate(sessions):
        received = re.findall(rb'd2m rcv op=8E [^\n]*?data=([0-9A-F]+)', session)
        replies = [body for body in received if body.startswith(b'1E00280000')]
        tests = b'1E002800000DD242036F010503030303030142'
        ready = b'1E0028000007D2420477010143'
        check(tests in replies and ready in replies and replies.index(tests) < replies.index(ready),
              'missing or out-of-order MU4 self-test and ready responses')
        if rejoined is not None:
            check(received.count(b'1E0028000006D24200060141') == 1,
                  'missing or repeated MU4 power-up')
            service = [i for i, frame in enumerate(received)
                       if frame.startswith(b'1E000C4000060001640001')]
            check(service and service[-1] > received.index(ready), 'missing final PC request')
            after = received[service[-1] + 1:]
            registration = b'1E0028D00003040160'
            ack = b'1E00287F0002D0%02X' % rejoined[boot]
            check(registration in after and ack in after[after.index(registration) + 1:],
                  'missing MU4 registration or mismatched board ACK')


def bridge_peer(process, log):
    # Only for exercising the auto-created PTY and tty0tty selection.
    # The pre-attached FBUSPORT test never reads this file to find a port.
    end = time.monotonic() + 15
    while process.poll() is None and time.monotonic() < end:
        if log.exists():
            with log.open('rb') as source:
                match = re.search(rb'\[fbus-bridge\] peer=(/dev/\S+) 115200 8N1',
                                  source.read(128 * 1024))
            if match:
                return match[1].decode()
        time.sleep(.01)
    raise RuntimeError('no FBUS peer announced')


def gammu_config(peer):
    # Gammu can request a B0 hangup. Some tty0tty drivers divide by zero
    # in set_termios. Only use a numeric Unix PTY allocated for this run.
    check(re.fullmatch(r'/dev/pts/[0-9]+', peer) and os.path.realpath(peer) == peer,
          'Gammu requires a Unix PTY')
    return f'[gammu]\ndevice = {peer}\nconnection = fbus\nsynchronizetime = no\n'


def gammu_result(text):
    def field(name):
        values = re.findall(r'^' + name + r'[ \t]*:[ \t]*(.+)$', text, re.M)
        check(len(values) == 1, 'missing or duplicate Gammu ' + name)
        return values[0].strip()

    model = re.fullmatch(r'(\d+) \(([A-Z0-9-]+)\)', field('Model'))
    release = re.fullmatch(r'(\d{2}\.\d{2})(?: [A-Z0-9]+)? \((\d\d-\d\d-\d\d)\)',
                           field('Firmware'))
    number = field('IMEI')
    check(model and release and re.fullmatch(r'[0-9]{15}', number),
          'malformed Gammu identification')
    return dict(model=model[1], product=model[2], version=release[1],
                date=release[2], imei=number)


def run_gammu(args, directory, env, cmd, log):
    program = shutil.which(os.environ.get('GAMMU', 'gammu'))
    check(program, 'install Gammu or set GAMMU to its executable path')
    # Only Gammu transmits. Its configuration contains neither a model
    # hint nor any expected handset values.
    env['GUIREALTIME'] = '1'
    cmd.append('FBUSPTY=1')
    config, report = directory / 'gammurc', directory / 'gammu.log'
    query = ['tools/cap.sh', '-m', '8', str(report), '--', program,
             '--config', str(config), '--identify']
    (directory / 'command.json').write_text(json.dumps(dict(
        command=cmd, env=env, query=query, reproduce=['./run', args.model, 'gammu', args.mode]),
        indent=2) + '\n')
    process = subprocess.Popen(cmd, env=env)
    try:
        peer = bridge_peer(process, log)
        config.write_text(gammu_config(peer))
        if args.model == '5510':
            # Passively observe the shared bus before handing it to Gammu.
            # Closing the observer first leaves a single reader on the PTY.
            with open(peer, 'rb', buffering=0) as observer, \
                    (directory / 'startup.jsonl').open('x') as stream:
                fd = observer.fileno()
                serial_setup(fd)
                Client(Wire(fd, stream)).listen_startup(60, mu4=True)
        else:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                pass
        check(process.poll() is None, 'phone exited before Gammu connected')
        client_env = dict(PATH=os.environ['PATH'], HOME=str(directory),
                          TMPDIR=str(directory), LC_ALL='C')
        status = subprocess.run(query, env=client_env, timeout=25)
        check(status.returncode == 0, 'Gammu failed, see ' + str(report))
        result = gammu_result(report.read_text(errors='replace'))
        verify(args.model, result)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
    check(process.returncode == 0, 'phone did not exit cleanly')
    backend = b'C54x' if args.mode == 'cosim=1' else b'event-driven cold loader'
    trace = log.read_bytes()
    check(trace.count(b'DSP backend = ' + backend) == 1, 'wrong backend')
    if args.model == '5510':
        verify_mu4(trace, 1)
    (directory / 'verified.json').write_text(json.dumps([result], indent=2) + '\n')
    number = result['imei'] if args.show_imei else '*' * 11 + result['imei'][-4:]
    print(f"PASS Gammu {args.mode} Nokia {result['model']} {result['product']} "
          f"V {result['version']} {result['date']} IMEI {number}", flush=True)


def run_test(args, directory):
    log = directory / 'launcher.log'
    env = dict(PATH=os.environ['PATH'], HOME=os.environ['HOME'], LANG='C.UTF-8',
               TMPDIR=str(directory), XDG_STATE_HOME=str(directory / 'state'),
               LCDOUT=str(directory / 'lcd.pgm'),
               SDL_VIDEODRIVER='dummy', SDL_AUDIODRIVER='dummy', GUIVSYNC='0',
               GUIREALTIME='0', MDILOG='1')
    mode = args.mode[-1]
    cmd = ['tools/cap.sh', '-m', '48', str(log), '--', './run',
           args.model, 'gui', '160000000' if args.gammu else '42000000', args.mode]
    if args.model == '5510':
        cmd += ['music=demo']
    if args.gammu:
        return run_gammu(args, directory, env, cmd, log)
    if args.warm:
        cmd += ['GUIREBOOTAT=36000000']
    fd = slave = process = saved = None
    try:
        with (directory / 'wire.jsonl').open('x', encoding='ascii') as stream:
            if args.bridge == 'port':
                fd, slave = pty.openpty()
                serial_setup(slave)
                os.set_blocking(fd, False)
                cmd.append('FBUSPORT=' + os.ttyname(slave))
                client = Client(Wire(fd, stream))
            else:
                cmd.append('FBUSPTY=1' if args.bridge == 'pty' else 'FBUSBRIDGE=1')
            (directory / 'command.json').write_text(json.dumps(dict(
                command=cmd, env=env, reproduce=['./run', args.model, 'fbus', args.mode,
                    '--bridge', args.bridge, '--repeat', str(args.repeat)] +
                    (['--warm'] if args.warm else []) + (['--negative'] if args.negative else [])),
                indent=2) + '\n')
            if args.bridge == 'port':
                client.wire.log('launch')
            process = subprocess.Popen(cmd, env=env)
            if args.bridge != 'port':
                peer = bridge_peer(process, log)
                fd = os.open(peer, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                saved = serial_setup(fd)
                client = Client(Wire(fd, stream))
                client.wire.log('peer', path=peer)
            successes = []
            rejoined = []
            for boot in range(1 + int(args.warm)):
                client.startup(60, mu4=args.model == '5510')
                for index in range(args.repeat):
                    result = client.identify()
                    verify(args.model, result)
                    successes.append(dict(boot=boot, read=index + 1, **result))
                    client.wire.log('verified', boot=boot, read=index + 1)
                    number = result['imei'] if args.show_imei else '*' * 11 + result['imei'][-4:]
                    print(f"PASS {'warm' if boot else 'cold'} {index+1} {args.mode} "
                          f"Nokia {result['model']} {result['product']} V {result['version']} "
                          f"{result['date']} IMEI {number}", flush=True)
                    if args.negative and index == 0:
                        client.reject_corrupt()
                if args.model == '5510':
                    rejoined.append(wait_mu4_rejoin(client))
            check(process.wait(timeout=120) == 0, 'launcher failed')

        # Post-run transport evidence only. No handset values are read
        # from the log and no log information goes back to the client.
        trace = log.read_bytes()
        backend = b'C54x' if mode == '1' else b'event-driven cold loader'
        check(trace.count(b'DSP backend = ' + backend) == 1 + int(args.warm), 'wrong backend')
        check(trace.count(b'[fbus-bridge] warm reboot, UART retained') == int(args.warm),
              'unexpected reboot count or UART reopened')
        check(b'GUIQUITAT reached' in trace, 'phone did not complete the run')
        if args.model == '5510':
            verify_mu4(trace, 1 + int(args.warm), rejoined)
        if args.negative:
            errors = re.findall(rb'd2m rcv op=8D len=1 +[^\n]*data=01\b', trace)
            check(len(errors) >= 1 + int(args.warm), 'missing DSP checksum error indication')
        (directory / 'verified.json').write_text(json.dumps(successes, indent=2) + '\n')
    finally:
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        if saved is not None:
            try:
                termios.tcsetattr(fd, termios.TCSANOW, saved)
            except termios.error:
                pass  # the emulator's PTY master has closed
        for port in (slave, fd):
            if port is not None:
                os.close(port)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', choices=EXPECTED)
    parser.add_argument('mode', nargs='?', choices=['cosim=0', 'cosim=1'], default='cosim=1')
    parser.add_argument('--repeat', type=int, choices=range(1, 5), default=1)
    parser.add_argument('--warm', action='store_true', help='also reboot in the same process')
    parser.add_argument('--negative', action='store_true', help='also send a bad checksum')
    parser.add_argument('--bridge', choices=['port', 'pty', 'auto'])
    parser.add_argument('--gammu', action='store_true', help='use Gammu --identify on a Unix PTY')
    parser.add_argument('--show-imei', action='store_true', help='display the full local identifier')
    args = parser.parse_args()
    if args.gammu and (args.bridge not in (None, 'pty') or args.warm or
                       args.negative or args.repeat != 1):
        parser.error('Gammu supports one identification on a Unix PTY only')
    args.bridge = args.bridge or ('pty' if args.gammu else 'port')
    os.umask(0o077)
    os.chdir(Path(__file__).resolve().parents[1])
    root = Path('tmp').absolute()
    root.mkdir(exist_ok=True)
    directory = Path(tempfile.mkdtemp(prefix='fbus-' + args.model + '.', dir=root))
    print('FBUS evidence', directory, flush=True)
    run_test(args, directory)


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError, termios.error, subprocess.TimeoutExpired) as error:
        sys.exit(f'FBUS startup failed: {error}')
