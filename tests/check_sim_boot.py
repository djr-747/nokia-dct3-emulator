#!/usr/bin/env python3
"""Check the offline 3310 NHM-5 v5.79 HLE boot with the default SIM and A5/0.

The reference is the 27 December 2026 release. SIMLOG contains up to 32
command and 48 response bytes. The saved card and LCD are checked separately.
"""
import argparse
import hashlib
from pathlib import Path

TRANSCRIPT = 'f4f8d6ac41010fac105bd732db9c8d05adfb2c49964d813b45e2450d5b93ef70'
CARD = '4fe24d478c91dfae3da3b16324cf3a5348eb81eab93b7385d747ace1f057d5ea'
SCREEN = '9a2f34b8f3972aa69462325ab784077f9e1da6e8a4071bf97e61b441b08437e4'


def compare(log):
    if log.stat().st_size > 12 * 1024**2:
        raise ValueError(f'over-size log: {log}')
    lines = log.read_bytes().splitlines()
    # Only the export path depends on the host. Keep the card detect
    # acknowledgement, every T=0 flush and all file control bytes verbatim.
    sim = [line for line in lines if line.startswith((b'[sim] ', b'[sim.t0] '))]
    exports = [line for line in sim if line.startswith(b'[sim] SIM_OUT ')]
    if len(exports) != 1 or not exports[0].endswith(b' (6493 bytes)'):
        raise ValueError(f'{log}: missing or unexpected card export')
    sim.remove(exports[0])
    digest = hashlib.sha256(b'\n'.join(sim)).hexdigest()
    if digest != TRANSCRIPT:
        raise ValueError(f'{log}: unexpected SIM transcript ({len(sim)} lines, {digest})')
    # Stages 2 and 3 advance on adjacent instructions. The call must arm on
    # the same instruction as stage 4, even with the DSP's host lock clear.
    observations = [line for line in lines if line.startswith(
        (b'REG-BTS ', b'REG-RESULT ', b'[gsm-mo] armed ', b'[pcmsink] '))]
    expected = [
        b'REG-RESULT verdict=SEARCHING step=0 reset_count=0 gui=0/1 bts=0 handset=0/0',
        b'REG-BTS stage=2 step=48097424',
        b'REG-BTS stage=3 step=48097425',
        b'REG-BTS stage=4 step=50105251',
        b'[gsm-mo] armed step=50105251 timeline=1 locked=0 frozen=1 serving=01 master_cycle=138599988',
        b'REG-BTS stage=5 step=51193008',
        b'REG-BTS stage=6 step=52153402',
        b'REG-BTS stage=7 step=52218274',
        b'REG-BTS stage=9 step=54198763',
        b'REG-BTS stage=COMPLETE epoch=1 lac=1 cid=1 arfcn=1 step=54198763',
        b'REG-RESULT verdict=REGISTERED step=55247339 reset_count=0 gui=1/1 bts=9 handset=1/1',
        b'REG-RESULT final verdict=REGISTERED step=72000000 reset_count=0 reset_reason=0 '
        b'reset_step=0 bts=9 handset_stable=1 gui=1/1 early_stop=0 pm_severity=0',
        b'[pcmsink] ch1=15585 samples nonzero=583 peak=5178 hash=986A208A '
        b'ch0=0 nonzero=0 hash=00000000 (rate 8000 Hz)',
    ]
    if observations != expected:
        raise ValueError(f'{log}: unexpected registration, call arming or audio sequence {observations!r}')
    for ext, reference in ('.pgm', SCREEN), ('.d3sim', CARD):
        path = log.with_suffix(ext)
        if hashlib.sha256(path.read_bytes()).hexdigest() != reference:
            raise ValueError(f'{path}: differs from the reference')
    print(f'{log}: 204 APDUs, 294 T=0 flushes, registration, call arming, PCM, card and display match')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', type=Path)
    for path in parser.parse_args().logs:
        compare(path)
