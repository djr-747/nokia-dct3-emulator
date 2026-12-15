"""Require all historical APDUs and explicitly account for corrected status data."""
from pathlib import Path
import sys

# TS 51.011 clauses 9.3 and 10. The old fixture advertised ALW
# for every operation, including replacing the subscriber identity.
ACCESS = {
    0x2FE2: '0F0044', 0x6F07: '140014', 0x6F39: '111044',
    0x6F7E: '110014', 0x6F3A: '110022', 0x6F3C: '110044',
}
REFERENCE = Path(__file__).parent / 'fixtures/sim/legacy-apdu.txt'


def compare(lines):
    original = REFERENCE.read_text().splitlines()
    received = list(lines)
    if len(received) != len(original):
        raise ValueError(f'expected {len(original)} commands, received {len(received)}')
    changed = 0
    for i, (before, after) in enumerate(zip(original, received), 1):
        command, reply = before.split()
        expected = bytearray.fromhex(reply)
        # TS 51.011 9.2.1 counts children only. The old directory scan
        # included the selected DF itself, even when it had no children.
        if command == 'A0C000000F':
            expected[8:11] = bytes.fromhex(ACCESS[int.from_bytes(expected[4:6], 'big')])
        if command in {'A0C0000017', 'A0F2000016'}:
            expected[14] -= 1
        # Byte 8 of EF_ACM advertises INCREASE in b7.
        elif command == 'A0C000000F' and expected[4:6] == b'\x6f\x39':
            expected[7] = 0x40
        # A valid record selector with a number past EOF is out of range.
        elif command == 'A0B21004B0':
            expected[:] = bytes.fromhex('9402')
        changed += bytes.fromhex(reply) != expected
        want = f'{command} {expected.hex().upper()}'
        if after.rstrip() != want:
            raise ValueError(f'command {i}: expected {want}, received {after.rstrip()}')
    print(f'GSM reference: {len(received)} commands, {changed} documented corrections')


if __name__ == '__main__':
    compare(sys.stdin)
