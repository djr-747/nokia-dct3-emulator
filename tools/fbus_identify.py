#!/usr/bin/env python3
"""Read firmware and handset identity from a 115200 8N1 FBUS-2 peer.

No emulator dependency. All input to the decoder comes from the serial
descriptor. See ref/gnokii/fbus-6110.txt for D1/D2 and 40/64,66.
"""
import argparse
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import select
import sys
import termios
import time
import tty

PHONE, PC, ACK = 0, 0x0C, 0x7F
SYNC = b'\x55' * 32
VERSION = (0xD1, bytes.fromhex('00 01 00 03 00'))
ENABLE = (0x40, bytes.fromhex('00 01 64 01'))
IDENTITY = (0x40, bytes.fromhex('00 01 66'))
DISABLE = (0x40, bytes.fromhex('00 01 64 00'))
POWER_ON = bytes.fromhex('1e ff 00 d0 00 03 01 01 e0 00 ff 2d')
POWER_ON_2 = bytes.fromhex('1e 14 00 f4 00 01 03 00 1d e1')
MODELS = {'NPM-5': '5510', 'NHM-5': '3310'}


class ProtocolError(ValueError):
    pass


class NoPayload(ProtocolError):
    pass


def check(condition, message):
    if not condition:
        raise ProtocolError(message)


def serial_setup(fd):
    original = termios.tcgetattr(fd)
    tty.setraw(fd, termios.TCSANOW)  # never flush the power-on frames
    cfg = termios.tcgetattr(fd)
    cfg[0] &= ~(termios.IXON | termios.IXOFF | termios.IXANY)
    cfg[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | getattr(termios, 'CRTSCTS', 0))
    cfg[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
    cfg[4] = cfg[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, cfg)
    os.set_blocking(fd, False)
    return original


def checksum(data):
    crc = [0, 0]
    for i, byte in enumerate(data):
        crc[i % 2] ^= byte
    return bytes(crc)


def packet(kind, body):
    raw = bytes([0x1E, PHONE, PC, kind]) + len(body).to_bytes(2, 'big') + body
    raw += b'\0' * (len(body) % 2)
    return raw + checksum(raw)


def request(command, seq):
    kind, data = command
    return packet(kind, data + bytes([1, seq]))


@dataclass(frozen=True)
class Frame:
    first_ns: int
    raw: bytes

    @property
    def kind(self):
        return self.raw[3]

    @property
    def body(self):
        return self.raw[6:6 + int.from_bytes(self.raw[4:6], 'big')]


class Decoder:
    """Retain the first-byte timestamp across arbitrary OS read boundaries."""
    def __init__(self):
        self.data = bytearray()
        self.first = None

    def feed(self, data, now):
        if not self.data:
            self.first = now
        self.data.extend(data)
        while self.data:
            check(self.data[0] == 0x1E, 'invalid media byte')
            if len(self.data) < 6:
                return
            n = int.from_bytes(self.data[4:6], 'big')
            check(0 < n < 492, 'invalid FBUS length')
            size = 8 + n + n % 2
            if len(self.data) < size:
                return
            raw = bytes(self.data[:size])
            del self.data[:size]
            check(not n % 2 or raw[-3] == 0, 'nonzero FBUS padding')
            check(checksum(raw) == b'\0\0', 'bad FBUS checksum')
            yield Frame(self.first, raw)
            self.first = now


class Wire:
    def __init__(self, fd, stream):
        self.fd = fd
        self.stream = stream
        self.decoder = Decoder()
        self.pending = []
        self.log('attached', baud=115200, mode='8N1',
                 utc=datetime.now(timezone.utc).isoformat())

    def log(self, event, **fields):
        t = time.monotonic_ns()
        check(self.stream.tell() < 8 * 1024 * 1024, 'wire log reached 8 MiB')
        print(json.dumps(dict(ns=t, event=event, **fields)), file=self.stream, flush=True)
        return t

    def send(self, data):
        start = time.monotonic_ns()
        left = data
        while left:
            check(select.select([], [self.fd], [], 1)[1], 'serial TX timeout')
            n = os.write(self.fd, left)
            check(n, 'serial TX closed')
            self.log('tx', hex=left[:n].hex())
            left = left[n:]
        if data != SYNC:
            self.log('sent', first_ns=start, hex=data.hex(), checksum=checksum(data).hex())
        return start

    def receive(self, deadline):
        while not self.pending:
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([self.fd], [], [], left)[0]:
                raise TimeoutError('no complete serial response')
            raw = os.read(self.fd, 4096)
            check(raw, 'serial RX closed')
            stamp = self.log('rx', hex=raw.hex())
            for frame in self.decoder.feed(raw, stamp):
                self.log('received', first_ns=frame.first_ns, hex=frame.raw.hex(),
                         checksum=checksum(frame.raw).hex())
                self.pending.append(frame)
        return self.pending.pop(0)


def firmware(payload):
    match = re.fullmatch(rb'\x01\x00\x00\x03V (\d{2}\.\d{2})\n(\d\d-\d\d-\d\d)\n'
                         rb'([A-Z0-9-]+)\n\(c\) NMP\.\x00', payload)
    check(match, 'malformed D2 firmware response')
    version, date, product = [s.decode('ascii') for s in match.groups()]
    datetime.strptime(date, '%d-%m-%y')
    check(product in MODELS, 'unsupported product type ' + product)
    return dict(version=version, date=date, product=product, model=MODELS[product])


def identity(payload):
    match = re.fullmatch(rb'\x01\x01\x66\x01(\d{15})\x00', payload)
    check(match, 'missing or malformed 40/66 IMEI response')
    imei = match[1].decode('ascii')
    digits = [int(c) * (1 + i % 2) for i, c in enumerate(imei)]
    check(any(digits) and sum(n // 10 + n % 10 for n in digits) % 10 == 0,
          'invalid IMEI check digit')
    return imei


class Client:
    def __init__(self, wire):
        self.wire = wire
        self.number = 0
        self.probing = False
        self.phone_seq = None
        self.last_notification = None

    def listen_startup(self, timeout, *, mu4=False):
        end = time.monotonic() + timeout
        while self.wire.receive(end).raw != POWER_ON:
            pass
        check(self.wire.receive(end).raw == POWER_ON_2, 'missing phone power-on sequence')
        self.wire.log('power_on')
        self.number = 0
        self.phone_seq = 0
        self.last_notification = None
        if mu4:
            # NPM-5 shares this wire. An early D1 can succeed while
            # interrupting the handset's own MU4 startup. Listen through
            # the 47/02 self-test, 4F ready query and final handset ACK.
            # Only the handset TX side is visible on the service cable.
            for kind, body in ((ACK, b'\xd0\0'), (0xd0, b'\x05\x01\x41'),
                               (ACK, b'\0\x01'), (0, b'\x42\xd2\x03\x47\x02\x01\x42'),
                               (ACK, b'\0\x02'), (0, b'\x42\xd2\x04\x4f\x01\x43'),
                               (ACK, b'\0\x03')):
                frame = self.wire.receive(end)
                check(frame.raw[1:3] == b'\x28\x00' and frame.kind == kind and frame.body == body,
                      'incomplete or out-of-order MU4 startup')
                if kind != ACK:
                    self.phone_seq = frame.body[-1] & 7
            self.wire.log('mu4_startup_complete')

    def startup(self, timeout, *, mu4=False):
        self.listen_startup(timeout, mu4=mu4)
        self.wire.send(SYNC)
        self.probing = True

    def next_frame(self, end, *, include_mu4=False):
        while True:
            frame = self.wire.receive(end)
            check(frame.raw != POWER_ON, 'phone restarted during request')
            check(frame.raw[2] == PHONE, 'reply source is not the phone')
            pc = frame.raw[1] == PC
            if frame.kind == ACK:
                check(len(frame.body) == 2, 'malformed ACK')
                if frame.raw[1] == 0x28:
                    # NPM-5 just accepted a music-board frame. Its duplicate
                    # check spans both peers, so mark our next request as
                    # the first of a new link. Phone TX stays continuous.
                    self.number = 0
            else:
                # MU4 commands and unsolicited notifications use the same
                # sequence space. Never ACK a frame addressed to another peer.
                check(len(frame.body) >= 2 and frame.body[-2] >= 1, 'missing fragment count')
                seq = frame.body[-1]
                check(seq & 0xF8 == 0x40, 'invalid phone sequence flags')
                if frame.raw == self.last_notification:
                    # A delayed client can see several retries of an
                    # unsolicited SIM/network update. Re-ACK it without
                    # advancing the counter or accepting it as a reply.
                    self.wire.send(packet(ACK, bytes([frame.kind, seq & 7])))
                    continue
                self.last_notification = frame.raw if pc and frame.kind not in (0x40, 0xd2) else None
                if self.phone_seq is not None:
                    check(seq & 7 == (self.phone_seq + 1) & 7, 'stale or missing phone frame')
                self.phone_seq = seq & 7
                if pc:
                    self.wire.send(packet(ACK, bytes([frame.kind, self.phone_seq])))
            if pc or (include_mu4 and frame.raw[1] == 0x28):
                return frame

    def send_request(self, command, corrupt=False):
        seq = 0x40 | (self.number & 7) | (0 if self.number else 0x20)
        self.number += 1
        raw = request(command, seq)
        if corrupt:
            raw = raw[:-1] + bytes([raw[-1] ^ 1])
        return self.wire.send(raw), seq

    def exchange(self, command, timeout=4):
        sent, seq = self.send_request(command)
        acked = False
        until = time.monotonic() + timeout
        while True:
            try:
                frame = self.next_frame(until)
            except TimeoutError as error:
                if acked:
                    raise NoPayload('ACK received without response payload') from error
                raise
            if frame.kind not in (ACK, 0xD2, 0x40):
                continue
            check(frame.first_ns >= sent, 'stale response predates request')
            if frame.kind == ACK:
                # Bit 7 is also set by some handsets on a busy shared bus.
                check(not acked and frame.body[0] == command[0] and
                      (frame.body[1] & 0x7f) == (seq & 7), 'unmatched or duplicate ACK')
                acked = True
                until = time.monotonic() + 1.0
                continue
            check(acked, 'unacknowledged response')
            check(frame.body[-2] == 1, 'fragmented identification response')
            data = frame.body[:-2]
            if command == VERSION:
                check(frame.kind == 0xD2, 'expected firmware response')
                reply = firmware(data)
                self.probing = False
                return reply
            check(frame.kind == 0x40, 'expected service response')
            if command == IDENTITY:
                return identity(data)
            check(len(data) == 12 and data[:4] == b'\x01\x01\x64\x03',
                  'expected extended-command confirmation')
            return None

    def query(self, command, timeout=6):
        # ROM6 can take over half a second to ACK after MBUS service.
        # Keep a single request outstanding on an established connection.
        # A premature retry would change the sequence under the first ACK.
        if not self.probing or command != VERSION:
            return self.exchange(command, min(timeout, 4.0))
        # The transport can acknowledge data before the service task is
        # ready. Reject that attempt. Each retry needs a fresh matching ACK
        # and a complete response within the new transaction.
        end = time.monotonic() + timeout
        while True:
            try:
                return self.exchange(command, .40)
            except (TimeoutError, NoPayload) as error:
                self.wire.log('request_rejected', command=command[1].hex(), reason=str(error))
                if time.monotonic() >= end:
                    raise

    def identify(self, timeout=20):
        result = self.query(VERSION, timeout)
        try:
            self.query(ENABLE)
            result['imei'] = self.query(IDENTITY)
        finally:
            self.query(DISABLE)
        self.wire.log('identification', **result)
        return result

    def reject_corrupt(self):
        self.send_request(VERSION, corrupt=True)
        end = time.monotonic() + .25
        while True:
            try:
                frame = self.next_frame(end)
            except TimeoutError:
                self.wire.log('corrupt_request_rejected')
                return
            check(frame.kind not in (ACK, 0xD2), 'phone accepted invalid wire checksum')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port', help='FBUS peer, for example /dev/pts/5')
    parser.add_argument('--log', type=Path, required=True, help='new private JSONL capture')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--live', action='store_true', help='query an already running phone')
    mode.add_argument('--mu4', action='store_true', help='wait for the 5510 music board at power-on')
    args = parser.parse_args()
    os.umask(0o077)
    fd = os.open(args.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        saved = serial_setup(fd)
        try:
            with args.log.open('x', encoding='ascii') as log:
                client = Client(Wire(fd, log))
                if args.live:
                    termios.tcflush(fd, termios.TCIFLUSH)
                    client.wire.send(SYNC)
                else:
                    client.startup(60, mu4=args.mu4)
                print(json.dumps(client.identify()))
        finally:
            termios.tcsetattr(fd, termios.TCSANOW, saved)
    finally:
        os.close(fd)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, termios.error) as error:
        sys.exit(f'FBUS identification failed: {error}')
