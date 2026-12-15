"""Compare the 3310 v5.79 benchmark with the original backend at ff05aff.

Only the two documented changes to file control data are reversible here.
SIMLOG records up to 32 command bytes and 48 response bytes. In this run
that covers every command, all response lengths and every SW, with only
the unused tails of the 15 empty SMS records omitted.
"""
import argparse
import hashlib
from pathlib import Path

TRANSCRIPT = '4958a03067da2dea683d0cb3dfb36656936a86e3da1c850d9d6ffa1a5744e4a6'
SCREEN = '9a2f34b8f3972aa69462325ab784077f9e1da6e8a4071bf97e61b441b08437e4'
ACCESS = {
    '010044': (0x6F05,),
    '110014': (0x6F7E,),
    '110022': (0x6F3A,),
    '110044': (0x6F30, 0x6F3C, 0x6F40, 0x6F42, 0x6F45, 0x6F4A, 0x6FB7),
    '140044': (0x6F14, 0x6F38, 0x6F3E, 0x6F3F, 0x6F48, 0x6F49, 0x6F4C),
}


def historical(line):
    if not line.startswith((b'[sim]  -> SW9000 len=15 :', b'[sim]  -> SW9000 len=23 :')):
        return line
    header, _, content = line.partition(b' : ')
    fields = bytearray.fromhex(content.decode('ascii'))
    if len(fields) == 15:
        fid = int.from_bytes(fields[4:6], 'big')
        if fid not in ACCESS.get(fields[8:11].hex(), ()):
            raise ValueError(f'unexpected access conditions for {fid:04X}: {content}')
        fields[8:11] = bytes(3)
    else:
        # The old directory count included the selected file itself.
        fields[14] += 1
    return header + b' : ' + fields.hex(' ').upper().encode('ascii')


def compare(log, legacy=False):
    if log.stat().st_size > 12 * 1024**2:
        raise ValueError(f'over-size log: {log}')
    lines = log.read_bytes().splitlines()
    sim = [line for line in lines if line.startswith((b'[sim] ', b'[sim.t0] '))]
    if not legacy:
        # The native reader also logs guest acknowledgement of card detect
        # and the host-side export. Verify these outside the wire transcript.
        ack = b'[sim] guest cleared FIQ7 present=1 cycle=14470872'
        if sim.count(ack) != 1:
            raise ValueError(f'{log}: missing or displaced initial card-detect acknowledgement')
        sim.remove(ack)
        exports = [line for line in sim if line.startswith(b'[sim] SIM_OUT ')]
        if len(exports) != 1 or not exports[0].endswith(b' (6493 bytes)'):
            raise ValueError(f'{log}: missing or unexpected card export')
        sim.remove(exports[0])
        sim = [historical(line) for line in sim]
    digest = hashlib.sha256(b'\n'.join(sim)).hexdigest()
    if digest != TRANSCRIPT:
        raise ValueError(f'{log}: unexpected SIM transcript ({len(sim)} lines, {digest})')
    for prefix in (b'REG-RESULT verdict=REGISTERED step=50124167 reset_count=0 ',
                   b'REG-RESULT final verdict=REGISTERED step=72000000 reset_count=0 '):
        if not any(line.startswith(prefix) for line in lines):
            raise ValueError(f'{log}: missing registration milestone {prefix}')
    # The native registration observers consume the same BTS event at
    # the same guest step, including when the DSP has no host SCH lock.
    # This also guards the audio clock during that part of the boot.
    for tag, sample in (
        (b'[gsm-mo] armed ', b'step=44969440 timeline=1 locked=0 frozen=1 '
                            b'serving=01 master_cycle=123299988'),
        (b'[pcmsink] ', b'ch1=15585 samples nonzero=583 peak=5178 hash=986A208A '
                       b'ch0=0 nonzero=0 hash=00000000 (rate 8000 Hz)'),
    ):
        if [line for line in lines if line.startswith(tag)] != [tag + sample]:
            raise ValueError(f'{log}: unexpected timing or data for {tag.decode().strip()}')
    if hashlib.sha256(log.with_suffix('.pgm').read_bytes()).hexdigest() != SCREEN:
        raise ValueError(f'{log}: handset display differs from the reference')
    print(f'{log}: 206 APDUs, 296 T=0 flushes, registration, call arming, PCM and display match')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--legacy', action='store_true', help='check the unmodified reference')
    parser.add_argument('logs', nargs='+', type=Path)
    args = parser.parse_args()
    for path in args.logs:
        compare(path, args.legacy)
