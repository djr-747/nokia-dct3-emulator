"""Stock NME-3 5.13 A keypad replays. Run under tools/safe_run.sh."""
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import struct
import subprocess
import tempfile
import zlib

ROOT = Path(__file__).resolve().parents[1]
CANONICAL = ROOT / "firmware/6090/NME-3/nvram/nme-3-v513-canonical.bin"
C54 = "COSIM=1"
HLE = "HLE_COLD_BOOT=1"


def press(keys, start, gap=10_000_000, hold=1_330_000):
    """Times in 13 MHz clock cycles, independent of the processor step budget."""
    return [dict(key=key, step=start + i * gap, hold=hold)
            for i, key in enumerate(keys.split())]


def card_file(image, directory, file_id):
    """One elementary file from a portable D3SIM v1 export."""
    card = image.read_bytes()
    assert card[:8] == b"D3SIM\0\1\0"
    length, checksum = struct.unpack_from("<II", card, 8)
    assert length == len(card) and checksum == zlib.adler32(card[16:])
    offset = 73
    for _ in range(struct.unpack_from("<H", card, 71)[0]):
        df, ef, size, _, _, _ = struct.unpack_from("<HHHBBB", card, offset)
        offset += 9
        assert offset + size <= len(card)
        if (df, ef) == (directory, file_id):
            return card[offset:offset + size]
        offset += size
    raise ValueError(f"No file {directory:04X}/{file_id:04X} in {image}")


class Replay:
    def __init__(self, name, backend, steps, keys, *, chip=CANONICAL, sim=None,
                 handset=False, live=False, options=(), timeout=420,
                 reader_restart=False, handset_sim=None):
        self.path = Path(tempfile.mkdtemp(prefix=f"6090-{name}-", dir=os.environ["TMPDIR"])).resolve()
        print(f"{name} {backend} in {self.path}", flush=True)
        self.saved = self.path / "d601.bin"
        self.radio = self.path / "radio.sim"
        self.handset = self.path / "handset.sim"
        log = self.path / "boot.log"
        env = dict(PATH=os.environ["PATH"], HOME=str(self.path), TMPDIR=str(self.path),
                   GSM_LINK="0", GSM_LIVE_PEER="1" if live else "0", MDILOG="1",
                   SIM_OUT=str(self.radio))
        if sim is not None:
            env["SIM_IN"] = str(sim)
        if handset_sim is not None:
            env.update(HS_SIM_IN=str(handset_sim), HS_SIM_OUT=str(self.handset))
        elif handset:
            env.update(HS_SIM_PROFILE="telstra", HS_SIM_OUT=str(self.handset))
        if chip.stat().st_size != 8192:
            raise ValueError(f"Expected an 8 KiB 6090 EEPROM at {chip}")
        args = ["tools/cap.sh", "-m", "24", str(log), "--", "./run", "6090", "boot",
                str(steps), backend, f"EE5110={chip}", f"EE5110SAVE={self.saved}",
                f"LCDOUT={self.path / 'end.pgm'}", "REPLAYSHOT=1", f"REPLAY_OUTDIR={self.path}",
                "REPLAY=" + json.dumps(keys, separators=(",", ":")), *options]
        subprocess.run(args, env=env, cwd=ROOT, timeout=timeout, check=True)
        self.log = log.read_text(errors="replace")
        self.data = self.saved.read_bytes()
        if len(self.data) != 8192 or self.log.count("REPLAY-LCD: state BEFORE") != len(keys):
            raise AssertionError(f"Incomplete keypad replay or EEPROM in {self.path}")
        if reader_restart:
            # The trace retains its first reboot verdict across both reader
            # changes. Require three completed registrations and a stable UI.
            self.require(f"REG-RESULT final verdict=RESET step={steps} reset_count=1 reset_reason=33 ")
            self.require("handset_stable=1 gui=1/1 early_stop=0 pm_severity=0")
            if self.log.count("REG-BTS stage=COMPLETE ") != 3:
                raise AssertionError(f"Incomplete SIM reader changes in {log}")
        else:
            self.require(f"REG-RESULT final verdict=REGISTERED step={steps} reset_count=0 ")
        self.require("=== stopped: budget reached ===")
        self.require("queued=0 held=00000 overflow=0")
        if not re.search(r"^\[rte2hj-lcd\] refreshes=[1-9]\d* rejected=0 ", self.log, re.M):
            raise AssertionError(f"Check handset LCD transfers in {log}")

    def require(self, text):
        if text not in self.log:
            raise AssertionError(f"Missing {text!r} in {self.path / 'boot.log'}")

    def screen(self, key_index, expected):
        file = self.path / ("end.pgm" if key_index is None else f"lcd_ks{key_index:02d}.pgm")
        actual = sha256(file.read_bytes()).hexdigest()
        if actual != expected:
            raise AssertionError(f"{file} has {actual}, expected {expected}")
