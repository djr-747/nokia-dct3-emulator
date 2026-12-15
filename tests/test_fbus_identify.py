#!/usr/bin/env python3
"""Offline FBUS tests with NPM-5 v3.50 and NHM-5 v5.79 serial frames.

Only the integration test talks to a handset. None of these byte strings
are sent to the emulator or used by the live verifier.
"""
import os
from pathlib import Path
import pty
import select
import sys
import termios
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from fbus_identify import (ACK, Client, Decoder, Frame, IDENTITY, NoPayload, POWER_ON,
                           POWER_ON_2, ProtocolError, VERSION, checksum, firmware,
                           identity, packet, request, serial_setup)
from fbus_startup import gammu_config, gammu_result, verify, verify_mu4, wait_mu4_rejoin

D1_ACK = bytes.fromhex('1e0c007f0002d100cf71')
D2 = bytes.fromhex('1e0c00d2002601000003562030332e35300a31312d30322d30320a4e504d2d35'
                   '0a286329204e4d502e00014125a1')
IMEI = bytes.fromhex('1e0c00400016010166013439303135343230353531303031310001447e26')
ALERT = bytes.fromhex('1e2800d000030501430058fa')
MU4_START = tuple(map(bytes.fromhex, (
    '1e28007f0002d000ce55', '1e2800d00003050141005afa', '1e28007f000200011e54',
    '1e280000000742d20347020142001fbb', '1e28007f000200021e57',
    '1e280000000642d2044f014359f0', '1e28007f000200031e56',
)))


def replace(raw, offset, value):
    data = bytearray(raw[:-2])
    data[offset] = value
    return bytes(data) + checksum(data)


class Recording:
    def __init__(self, *frames):
        self.frames = iter(frames)
        self.sent = []
        self.events = []

    def log(self, event, **fields):
        self.events.append(event)

    def send(self, frame):
        self.sent.append(frame)
        return 10

    def receive(self, end):
        try:
            frame = next(self.frames)
        except StopIteration:
            raise TimeoutError from None
        return frame if isinstance(frame, Frame) else Frame(20, frame)


class ProtocolTests(unittest.TestCase):
    def test_mu4_startup_is_passive_until_last_ack(self):
        wire = Recording(POWER_ON, POWER_ON_2, *MU4_START, D1_ACK, replace(D2, -1, 0x44))
        client = Client(wire)
        client.startup(60, mu4=True)
        self.assertEqual(wire.events, ['power_on', 'mu4_startup_complete'])
        self.assertEqual(wire.sent, [b'\x55' * 32])
        self.assertEqual(client.exchange(VERSION)['model'], '5510')
        plain = Recording(POWER_ON, POWER_ON_2)
        Client(plain).startup(60)
        self.assertEqual(plain.sent, [b'\x55' * 32])

    def test_missing_or_misrouted_mu4_response_blocks_transmission(self):
        for i, frame in enumerate(MU4_START):
            for unexpected in ((), (POWER_ON,), (replace(frame, 1, 0x0c),),
                               (replace(frame, -1, 0xff),), (MU4_START[i - 1],)):
                wire = Recording(POWER_ON, POWER_ON_2, *MU4_START[:i], *unexpected)
                with self.assertRaises((ProtocolError, TimeoutError)):
                    Client(wire).startup(60, mu4=True)
                self.assertFalse(wire.sent)

    def test_each_boot_needs_music_board_payloads(self):
        rx = b'[mdi] event d2m rcv op=8E len=19 data='
        test = rx + b'1E002800000DD242036F010503030303030142\n'
        ready = rx + b'1E0028000007D2420477010143\n'
        again = b'[fbus-bridge] warm reboot, UART retained\n'
        verify_mu4(test + ready + again + test + ready, 2)
        for partial in (test, ready, ready + test, test.replace(b'0303', b'0301') + ready):
            with self.assertRaises(ProtocolError):
                verify_mu4(partial + again + test + ready, 2)

    def test_music_board_rejoins_after_service(self):
        ack, response = MU4_START[:2]
        update = bytes.fromhex('1e0c00090006010800800140')
        wire = Recording(update + checksum(update), ack, response)
        client = Client(wire)
        client.phone_seq = 7
        self.assertEqual(wait_mu4_rejoin(client), 1)
        self.assertEqual(wire.events, ['mu4_rejoined'])
        self.assertEqual(wire.sent, [packet(ACK, b'\x09\0')])
        for frames in ((ack,), (response,), (ack, ack), (ack, POWER_ON),
                       (ack, replace(response, 6, 4)), (ack, ALERT),
                       (replace(ack, 7, 1), response), (ack, replace(response, 1, 0x0c))):
            client = Client(Recording(*frames))
            client.phone_seq = 0
            with self.assertRaises((TimeoutError, ProtocolError)):
                wait_mu4_rejoin(client)

    def test_rejoin_needs_matching_board_ack_without_another_powerup(self):
        def trace(*frames):
            return b''.join(b'[mdi] event d2m rcv op=8E data=' + f + b'\n' for f in frames)
        power = b'1E0028000006D24200060141'
        start = trace(power, b'1E002800000DD242036F010503030303030142',
                      b'1E0028000007D2420477010143')
        service = b'1E000C400006000164000143'
        reg = b'1E0028D00003040160'
        ack = b'1E00287F0002D001'
        verify_mu4(start + trace(service, reg, ack), 1, [1])
        for tail in ((reg, ack), (service, ack), (service, ack, reg),
                     (service, reg, ack[:-1] + b'2'), (service, reg, ack, power)):
            with self.assertRaises(ProtocolError):
                verify_mu4(start + trace(*tail), 1, [1])

    def test_serial_line_preserves_binary_bytes(self):
        master, peer = pty.openpty()
        try:
            initial = termios.tcgetattr(peer)
            flow = termios.IXON | termios.IXOFF | termios.IXANY
            initial[0] |= flow
            termios.tcsetattr(peer, termios.TCSANOW, initial)
            serial_setup(peer)
            cfg = termios.tcgetattr(peer)
            self.assertEqual(cfg[4:6], [termios.B115200] * 2)
            self.assertEqual(cfg[2] & (termios.CSIZE | termios.CSTOPB | termios.PARENB),
                             termios.CS8)
            self.assertEqual(cfg[0] & flow, 0)
            payload = bytes.fromhex('1e0011130d0aff')
            self.assertEqual(os.write(master, payload), len(payload))
            received = bytearray()
            while len(received) < len(payload):
                self.assertTrue(select.select([peer], [], [], 1)[0])
                chunk = os.read(peer, 32)
                self.assertTrue(chunk)
                received.extend(chunk)
            self.assertEqual(received, payload)
        finally:
            os.close(peer)
            os.close(master)

    def test_gammu_uses_only_numeric_unix_ptys(self):
        config = gammu_config('/dev/pts/12345')
        self.assertIn('device = /dev/pts/12345\n', config)
        self.assertIn('connection = fbus\n', config)
        for path in ('/dev/tnt1', '/dev/ttyUSB0', '/dev/ptmx', '/dev/pts/../tnt1',
                     '/dev/pts/1\nconnection = at', '/dev/pts/foo', '/dev/pts/1\n'):
            with self.subTest(path=path), self.assertRaises(ProtocolError):
                gammu_config(path)

    def test_gammu_requires_active_handset_identity(self):
        report = ('Model                : 5510 (NPM-5)\n'
                  'Firmware             : 03.50 A (11-02-02)\n'
                  'IMEI                 : 490154205510011\n'
                  'Original IMEI        : 490154203237518\n')
        result = gammu_result(report)
        self.assertEqual(result['imei'], '490154205510011')
        verify('5510', result)
        for bad in (report.replace('IMEI ', 'Serial '), report + 'IMEI : 490154205510011\n',
                    report.replace('490154205510011', '490154203237518'),
                    report.replace('011\n', '01\n'), report.replace('Model', 'Device'),
                    report.replace('03.50 A', '03.51'), report.replace('11-02-02', '')):
            with self.subTest(report=bad), self.assertRaises(ProtocolError):
                verify('5510', gammu_result(bad))

    def test_wire_requests(self):
        self.assertEqual(request(VERSION, 0x60).hex(), '1e000cd10007000100030001600072d5')
        self.assertEqual(request(IDENTITY, 0x42).hex(), '1e000c4000050001660142003645')
        self.assertEqual(packet(ACK, b'\xd2\x01').hex(), '1e000c7f0002d201c07c')

    def test_arbitrary_serial_splits(self):
        data = POWER_ON + POWER_ON_2 + D1_ACK + D2 + IMEI
        for split in range(len(data) + 1):
            decoder = Decoder()
            frames = list(decoder.feed(data[:split], 1)) + list(decoder.feed(data[split:], 2))
            self.assertEqual([f.raw for f in frames], [POWER_ON, POWER_ON_2, D1_ACK, D2, IMEI])
            self.assertEqual(frames[-1].first_ns, 1 if split > len(data) - len(IMEI) else 2)
            self.assertFalse(decoder.data)

    def test_reject_bad_wire(self):
        for bad in [b'\x1c', D2[:4] + b'\x01\xec', D2[:4] + b'\0\0',
                    D2[:-1] + b'\0', D2[:-2] + b'\0\xa1', replace(POWER_ON, -1, 42)]:
            with self.subTest(bad=bad), self.assertRaises(ProtocolError):
                list(Decoder().feed(bad, 0))
        self.assertEqual(list(Decoder().feed(D2[:-1], 0)), [])

    def test_wire_only_decoding(self):
        wire = Recording(D1_ACK, D2)
        client = Client(wire)
        client.phone_seq = 0
        result = client.exchange(VERSION)
        self.assertEqual(result, dict(version='03.50', date='11-02-02', product='NPM-5', model='5510'))
        self.assertEqual(wire.sent[1].hex(), '1e000c7f0002d201c07c')
        result['imei'] = identity(Frame(1, IMEI).body[:-2])
        verify('5510', result)
        for field, value in [('imei', '490154203237518'), ('date', '12-02-02'),
                             ('product', 'NHM-5'), ('model', '3310'), ('version', '05.79')]:
            with self.subTest(field=field), self.assertRaises(ProtocolError):
                verify('5510', {**result, field: value})

    def test_incomplete_transaction(self):
        with self.assertRaises(TimeoutError):
            Client(Recording()).exchange(VERSION)
        with self.assertRaises(NoPayload):
            Client(Recording(D1_ACK)).exchange(VERSION)
        for pair in [(D2,), (D1_ACK, D1_ACK), (D1_ACK, IMEI),
                     (replace(D1_ACK, 7, 1), D2), (replace(D1_ACK, 6, 0x40), D2),
                     (D1_ACK, Frame(9, D2)), (D1_ACK, replace(D2, 2, 12)),
                     (D1_ACK, replace(D2, -2, 2)), (D1_ACK, replace(D2, -1, 1)),
                     (D1_ACK, POWER_ON)]:
            with self.subTest(pair=pair), self.assertRaises(ProtocolError):
                Client(Recording(*pair)).exchange(VERSION)

    def test_mu4_is_not_the_service_peer(self):
        wire = Recording(ALERT, IMEI)
        client = Client(wire)
        client.phone_seq = 2
        self.assertEqual(client.next_frame(0).raw, IMEI)
        self.assertEqual(wire.sent, [packet(ACK, b'\x40\x04')])

    def test_reclaim_link_after_track_update(self):
        # NPM-5 v3.50 just acknowledged U301's sequence 4. A PC
        # continuing at 4 would get a duplicate ACK and no D2.
        board_ack = bytes.fromhex('1e28007f000200041e51')
        wire = Recording(board_ack, D1_ACK, D2)
        client = Client(wire)
        client.number = 4
        client.phone_seq = 0
        self.assertEqual(client.next_frame(0, include_mu4=True).raw, board_ack)
        self.assertEqual(client.exchange(VERSION)['version'], '03.50')
        self.assertEqual(wire.sent, [request(VERSION, 0x60), packet(ACK, b'\xd2\x01')])
        self.assertEqual(client.send_request(IDENTITY)[1], 0x41)

    def test_board_ack_does_not_reset_incoming_sequence(self):
        wire = Recording(MU4_START[0], D1_ACK, D2)
        client = Client(wire)
        client.phone_seq = 1
        with self.assertRaisesRegex(ProtocolError, 'stale'):
            client.exchange(VERSION)

    def test_warm_boot_starts_a_new_pc_sequence(self):
        wire = Recording(POWER_ON, POWER_ON_2)
        client = Client(wire)
        client.number = 4
        client.startup(1)
        self.assertEqual(client.send_request(VERSION)[1], 0x60)

    def test_retransmitted_unsolicited_notification(self):
        update = bytes.fromhex('1e0c000a000c0108007101000102030201451d36')
        wire = Recording(update, update, replace(D2, -1, 0x46))
        client = Client(wire)
        self.assertEqual(client.next_frame(0).kind, 0x0a)
        self.assertEqual(client.next_frame(0).kind, 0xd2)
        self.assertEqual(wire.sent[:2], [packet(ACK, b'\x0a\x05')] * 2)

    @patch('fbus_identify.time.monotonic', return_value=0)
    def test_live_ack_after_mbus_does_not_start_a_second_request(self, _clock):
        # A 3310 v5.79 returned the first ACK 560 ms after leaving MBUS.
        class SlowAck(Recording):
            def receive(self, end):
                if end < .56:
                    raise AssertionError('live deadline precedes the recorded ACK')
                return super().receive(end)

        wire = SlowAck(bytes.fromhex('1e0c007f0002d106cf77'),
                       bytes.fromhex('1e0c00d2002601000003562030352e37390a31312d31312d3032'
                                     '0a4e484d2d350a286329204e4d502e00014537a0'))
        client = Client(wire)
        client.number = 6
        client.phone_seq = 4
        self.assertEqual(client.query(VERSION)['version'], '05.79')
        self.assertEqual(wire.sent, [request(VERSION, 0x46), packet(ACK, b'\xd2\x05')])

    @patch('fbus_identify.time.monotonic', return_value=0)
    def test_only_boot_probes_use_the_short_deadline(self, _clock):
        class TimedWire(Recording):
            def receive(self, end):
                deadlines.append(end)
                return super().receive(end)

        deadlines = []
        wire = TimedWire(POWER_ON, POWER_ON_2, D1_ACK, D2,
                         replace(D1_ACK, 7, 1), replace(D2, -1, 0x42),
                         POWER_ON, POWER_ON_2, D1_ACK, D2)
        client = Client(wire)
        client.startup(60)
        client.query(VERSION)
        client.query(VERSION)
        client.startup(60)
        client.query(VERSION)
        self.assertEqual(deadlines, [60, 60, .40, 1, 4, 1, 60, 60, .40, 1])

    def test_live_timeout_does_not_retry_or_accept_an_ack_alone(self):
        class SingleRequest(Recording):
            def send(self, frame):
                if self.sent:
                    raise AssertionError('unexpected retry on a live connection')
                return super().send(frame)

        for frames, error in (([], TimeoutError), ([D1_ACK], NoPayload)):
            wire = SingleRequest(*frames)
            with self.assertRaises(error):
                Client(wire).query(VERSION, timeout=0.01)
            self.assertEqual(wire.sent, [request(VERSION, 0x60)])

    def test_unanswered_boot_probe_retries_with_a_new_sequence(self):
        class Booting(Recording):
            def receive(self, end):
                if self.sent == [b'\x55' * 32, request(VERSION, 0x60)]:
                    raise TimeoutError('not ready')
                return super().receive(end)

        wire = Booting(POWER_ON, POWER_ON_2, replace(D1_ACK, 7, 1), D2)
        client = Client(wire)
        client.startup(60)
        self.assertEqual(client.query(VERSION)['version'], '03.50')
        self.assertEqual(wire.events, ['power_on', 'request_rejected'])
        self.assertEqual(wire.sent[1:], [request(VERSION, 0x60), request(VERSION, 0x41),
                                       packet(ACK, b'\xd2\x01')])

    def test_stale_sequence(self):
        for prev in (1, 5):
            client = Client(Recording(D1_ACK, D2))
            client.phone_seq = prev
            with self.assertRaisesRegex(ProtocolError, 'stale'):
                client.exchange(VERSION)

    def test_bad_payloads(self):
        data = Frame(1, IMEI).body[:-2]
        for bad in (b'', data[1:], data[:-1], data[:-2] + b'2\0', data[:4] + b'0' * 15 + b'\0'):
            with self.assertRaises(ProtocolError):
                identity(bad)
        data = Frame(1, D2).body[:-2]
        for bad in (b'', data[:-1], data.replace(b'11-02', b'32-00'), data.replace(b'NPM', b'XYZ')):
            with self.assertRaises(ValueError):
                firmware(bad)


if __name__ == '__main__':
    unittest.main()
