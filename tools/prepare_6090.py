#!/usr/bin/env python3
"""Install local NME-3 5.13 A lab inputs without touching a working save."""
import argparse
import hashlib
import os
from pathlib import Path
import re
import subprocess
import tempfile

from mcu_id import fw_build_id, read_mcu_id

ROOT = Path(__file__).resolve().parents[1]
STORE = ROOT / "firmware/6090/NME-3"
IMAGE = STORE / "v5.13/Nokia 6090 NME-3 v5.13 A.fls"
CHIP = STORE / "nvram/nme-3-test.bin"
FACTORY = STORE / "nvram/nme-3-v513-stock.bin"
RESET = STORE / "nvram/nme-3-v513-reset.bin"
CANONICAL = STORE / "nvram/nme-3-v513-canonical.bin"
RESET_SHA = "d5cbc82b8fca48cae3e889efb349a1e34cb6686a849aebb253c0fc4878137a66"
FACTORY_SHA = "23947c513b7dde7fcf27e6e632311b07f97a6471cf5b0350475ccf0a6c4c2b40"
STOCK = "b35e4eb991ad49fa82e819be6a32702725fa08f4bb58e0e34e8e90a16ff167ad"
TEST_CHIP = "1ccc2733c899b22277d03e931f78e19ec8669cbd79d65e4a9b2b27bc61fa13bc"
SEED_SHA = "4bf6a5e93103a5cc5fb21ac540f6823620554400e227fe9289c3d1ac35f8c9c8"


def read_file(path, sizes):
    with path.open("rb") as stream:
        data = stream.read(max(sizes) + 1)
    if len(data) not in sizes:
        raise ValueError(f"unexpected size for {path}")
    return data


def check_image(data):
    tag = read_mcu_id(data)
    if (not tag or tag.type != "NME-3" or fw_build_id(data) != 0x46511C63
            or hashlib.sha256(data).hexdigest() != STOCK):
        raise ValueError("the 6090 requires stock NME-3 5.13 A")


def factory_chip(path):
    data = read_file(path, (8192,))
    if hashlib.sha256(data).hexdigest() != FACTORY_SHA:
        raise ValueError("unexpected NME-3 factory chip, supply a personal save via EE5110 instead")
    return data


def test_chip(backup=None):
    if backup:
        data = read_file(backup, (8192, 16384))
    elif CHIP.is_file():
        data = read_file(CHIP, (8192,))
    else:
        raise ValueError("supply --service-tool, --factory-chip, --reset-chip or a local --test-chip")
    if len(data) == 16384 and data[8192:] == b"\xff" * 8192:
        data = data[:8192]
    if len(data) != 8192 or hashlib.sha256(data).hexdigest() != TEST_CHIP:
        raise ValueError("unexpected test chip, supply a personal 8 KiB save via EE5110 instead")
    return data


def service_seed():
    """Reproduce the initial settings for an unassigned NME-3 test board."""
    # Two settings areas in the original board are identical to NSE-3.
    # Read them from the same reviewed source as the native emulator.
    source = (ROOT / "src/models/eeprom_blobs.c").read_text()
    array = re.search(r"const uint8_t EE_NSE3\[8192\] = \{([^}]+)\};", source)
    if not array:
        raise ValueError("missing NSE-3 settings template")
    common = bytes(int(x, 16) for x in re.findall(r"0x([a-fA-F0-9]{2})", array[1]))
    if len(common) != 8192:
        raise ValueError("invalid NSE-3 settings template")
    data = bytearray(b"\xff" * 8192)
    data[0x40:0x5C] = common[0x40:0x5C]
    data[0x68:0x110] = common[0x68:0x110]
    # Preserve the starting conditions for menu 4-4. The radio writes
    # its own defaults before canonical_chip fills the incomplete records.
    data[0x25C] = 7
    data[0x260:0x26C] = bytes((0, 15, 11, 7, 15, 12, 15, 15, 12, 10, 8, 5))
    data[0x2D9] = 0xAA
    data[0x330:0x334] = bytes((16, 0, 176, 136))
    data[0x338:0x35B] = bytes(35)
    data[0x339], data[0x33B], data[0x33F] = 2, 4, 11
    data[0x350], data[0x359] = 17, 33
    # The stock fixture includes non-zero test counters. These let us
    # distinguish what a menu reset preserves from Clear timers (6-1-5).
    data[0x36C:0x384] = bytes.fromhex("00011800 00000032 00000000 0000000a 00010100 11000000")
    data[0x3F2] = 0
    if hashlib.sha256(data).hexdigest() != SEED_SHA:
        raise ValueError("unexpected NME-3 test board settings")
    return bytes(data)


def new_board(service):
    """Ask the offline service tool to format a fresh virtual radio."""
    blank = service_seed()
    with tempfile.TemporaryDirectory(dir=STORE, prefix=".board-") as tmp:
        source = Path(tmp) / "empty.bin"
        dest = Path(tmp) / "factory.bin"
        source.write_bytes(blank)
        subprocess.run([service.resolve(strict=True), "eeprom", "provision",
                        "--model", "6090", "--cobba", "00609042",
                        "--imei", "490154206090013", "-o", dest, source], check=True)
        return factory_chip(dest)


READERS = {"radio": (0, 1), "handset": (1, 0)}


def reader_chip(seed, first):
    # NME-3 5.13 A user setting 4-2-7 in record 0702. The two bytes
    # select the first reader and the alternate when the first is empty.
    if len(seed) != 8192:
        raise ValueError("expected an 8 KiB EEPROM")
    return seed[:0x347] + bytes(READERS[first]) + seed[0x349:]


def reset_chip(path):
    """Accept only a complete menu 4-4 capture from the pinned virtual board."""
    data = read_file(path, (8192,))
    if hashlib.sha256(data).hexdigest() != RESET_SHA:
        raise ValueError("unexpected 5.13 A reset capture, use EE5110 for personal saves")
    return data


def run_guard():
    # A fresh install can run inside an existing safe_run unit. Do not
    # recursively lock it or start a second systemd memory scope.
    proc = Path("/proc/self/cgroup")
    if proc.exists():
        for line in proc.read_text().splitlines():
            if line.startswith("0::/") and re.fullmatch(r"dct3-safe-.*\.service", Path(line).name):
                limit = Path("/sys/fs/cgroup") / line[4:] / "memory.max"
                if limit.is_file() and limit.read_text().strip().isdigit():
                    return []
    return ["tools/safe_run.sh", "--kind", "build", "--"]


def capture_reset():
    """Run the stock radio's menu, with its normal reader and keypad paths."""
    with tempfile.TemporaryDirectory(dir=STORE, prefix=".reset-") as tmp:
        path = Path(tmp)
        guard = run_guard()
        # An existing trace executable may predate the native 6090 profile.
        subprocess.run([*guard, "env", f"TMPDIR={path}", "make", "-j2", "build/dct3_boot_trace"],
                       cwd=ROOT, check=True)
        output = path / "d601.bin"
        source = reader_path(FACTORY, "handset")
        log = path / "boot.log"
        # Isolate the emulated SIM and EEPROM from the developer's saved
        # cards and keep this replay entirely on the built-in local cell.
        cmd = [*guard, "tools/cap.sh", "-m", "16", log, "--", "env", "-i",
               f"PATH={os.environ['PATH']}", f"HOME={path}", f"TMPDIR={path}",
               f"SIM_OUT={path / 'radio.sim'}", "GSM_LINK=0", "GSM_LIVE_PEER=1",
               "./run", "6090", "boot", "221000000", "HLE_COLD_BOOT=1",
               f"EE5110={source}", f"EE5110SAVE={output}", f"LCDOUT={path / 'lcd.pgm'}",
               "REPLAY=tests/fixtures/6090-restore.json"]
        print("Restoring NME-3 settings through menu 4-4...", flush=True)
        if subprocess.run(cmd, cwd=ROOT).returncode:
            tail = log.read_text(errors="replace")[-1200:] if log.exists() else ""
            raise ValueError(f"menu 4-4 replay failed\n{tail}")
        return reset_chip(output)


def canonical_path(first):
    return CANONICAL if first == "handset" else reader_path(CANONICAL, first)


def canonical_chip(reset, first, image):
    """Complete a menu 4-4 capture without replacing the radio's own defaults."""
    if len(image) != 2 << 20:
        raise ValueError("expected a 2 MiB firmware image")
    data = bytearray(reader_chip(reset, first))
    # NME_AUDIO_DEFAULTS loads 10 initial bytes and two 16-bit parameters.
    # Preserve the last two bytes of 0301 as the firmware does. The 0302
    # level array has ten profiles plus two reserved bytes. The caller
    # validates the complete NME-3 image before reading either record.
    data[0x240:0x24A] = image[0xC972C:0xC9736]
    data[0x24A:0x24C] = image[0xE2AF4:0xE2AF6]
    data[0x24C:0x24E] = image[0xE2AF8:0xE2AFA]
    data[0x250:0x25C] = image[0xE2AFC:0xE2B08]
    data[0x2D9] = 0x41  # 0604 after exiting Net monitor, test 00
    # The initial boot also records the test SIM here. Start the board
    # with the empty service-image field so the first user SIM supplies it.
    data[0x3B8:0x3C0] = b"\xff" * 8
    # Menu 2-6 reads a NUL-terminated voice mailbox number. A blank
    # EEPROM otherwise opens the editor with 31 invalid characters.
    if data[0x418:0x437] == b"\xff" * 31:
        data[0x418] = 0
    # Erasing the welcome note clears all 37 bytes. Set midnight then
    # switch off the alarm to clear its four bytes.
    if data[0x440:0x465] == b"\xff" * 37:
        data[0x440:0x465] = bytes(37)
    if data[0x4C4:0x4C8] == b"\xff" * 4:
        data[0x4C4:0x4C8] = bytes(4)
    # On NME-3 5.13 A, AT+CPBW=<index> clears the number length and
    # the first name byte in a 32-byte ME record. An erased slot (FF)
    # otherwise reads back as a spurious name despite an empty count.
    # Leave used slots alone and keep scratch bytes out of fresh records.
    for offset in range(0x6C8, 0x1988, 32):
        if data[offset:offset + 32] == b"\xff" * 32:
            data[offset:offset + 32] = bytes(32)
    # Menu 3-4 All writes 32 bytes of each 33-byte slot. Leave the
    # unused final byte intact and initialise only empty record contents.
    # Copying the full menu output would import stale scratch buffer data.
    for offset in range(0x1988, 0x1CC1, 33):
        data[offset:offset + 32] = bytes(32)
    data[0x1CC1:0x1CC3] = bytes(2)  # 0730 call list counts
    # Menu 6-1-5 Clear timers, on a fresh copy only. The lab chip has
    # old call times and an erased total. The intervening records
    # include charging preferences and are independent of durations.
    for offset in (0x36C, 0x374, 0x37C, 0x384):
        data[offset:offset + 4] = bytes(4)

    # NME-3 5.13 A, AT&F followed by AT&W0, AT&W1 and AT&Y0.
    # Record 1001 selects one of the two 48-byte S-register banks.
    modem = bytes((
        0, 0, 43, 13, 10, 8, 0, 60, 2, 0, 100, 0, 50, 0, 10, 0,
        0, 0, 0, 0, 0, 112, 16, 0, 0, 0, 0, 0, 17, 19, 9, 1,
        0, 0, 2, 7, 0, 0, 0, 0, 0, 1, 61, 61, 48, 6, 0, 0,
    ))
    data[0x1D08] = 0
    data[0x1D09:0x1D39] = modem  # 1002
    data[0x1D39:0x1D69] = modem  # 1003
    return bytes(data)


def reader_path(chip, first):
    return chip.with_name(f"{chip.stem}-{first}.bin")


def install(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        if read_file(path, (len(data),)) != data:
            raise ValueError(f"leaving existing file alone: {path}")
        return
    # A concurrent installer or a new save must never be overwritten.
    with tempfile.NamedTemporaryFile(dir=path.parent) as temp:
        temp.write(data)
        temp.flush()
        os.link(temp.name, path)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--firmware", type=Path, help="stock 2 MiB NME-3 5.13 A image")
    chips = ap.add_mutually_exclusive_group()
    chips.add_argument("--test-chip", type=Path, help="original 6090 development EEPROM")
    chips.add_argument("--factory-chip", type=Path, help="provisioned NME-3 virtual factory chip")
    chips.add_argument("--service-tool", type=Path,
                       help="create a fresh virtual board with the local offline dct3 CLI")
    chips.add_argument("--reset-chip", type=Path,
                       help="install directly from the exact stock menu 4-4 capture")
    ap.add_argument("--check", nargs=2, type=Path, metavar=("FLASH", "EEPROM"),
                    help="verify launcher inputs without installing files")
    args = ap.parse_args()
    try:
        if args.check:
            flash, chip = args.check
            image = read_file(flash, (2 << 20,))
            check_image(image)
            data = read_file(chip, (8192,))
            if chip.resolve() == FACTORY.resolve() and hashlib.sha256(data).hexdigest() != FACTORY_SHA:
                raise ValueError("the factory chip has changed, keep saves separate")
            if chip.resolve() == CHIP.resolve() and hashlib.sha256(data).hexdigest() != TEST_CHIP:
                raise ValueError("the archived test chip has changed, keep saves separate")
            if chip.resolve() == RESET.resolve():
                reset_chip(chip)
            for first in READERS:
                if chip.resolve() == canonical_path(first).resolve():
                    if data != canonical_chip(reset_chip(RESET), first, image):
                        raise ValueError("the canonical 6090 chip has changed, keep saves separate")
            for source in (CHIP, FACTORY):
                for first in READERS:
                    if chip.resolve() == reader_path(source, first).resolve():
                        seed = factory_chip(source) if source == FACTORY else test_chip(source)
                        if data != reader_chip(seed, first):
                            raise ValueError("the reader settings copy has changed, keep saves separate")
            return
        archive = ROOT / "firmware/archive/_unsorted"
        flash = args.firmware or next((p for p in (
            IMAGE, archive / "Nokia NME3 NME-3 v5.13 A.fls",
            archive / "Nokia NME-3 v5.13 A.fls") if p.is_file()), None)
        if not flash:
            raise ValueError("supply a local image with --firmware")
        data = read_file(flash, (2 << 20,))
        check_image(data)
        if args.service_tool:
            STORE.mkdir(parents=True, exist_ok=True)
            chip = FACTORY
            seed = new_board(args.service_tool)
        elif args.reset_chip:
            chip = RESET
            seed = reset_chip(args.reset_chip)
        elif args.factory_chip or (not args.test_chip and FACTORY.is_file()):
            chip = FACTORY
            seed = factory_chip(args.factory_chip or chip)
        elif not args.test_chip and RESET.is_file():
            chip = RESET
            seed = reset_chip(chip)
        else:
            chip = CHIP
            seed = test_chip(args.test_chip)
        install(IMAGE, data)
        install(chip, seed)
        if chip != RESET:
            for first in READERS:
                install(reader_path(chip, first), reader_chip(seed, first))
        if chip in (FACTORY, RESET):
            reset = reset_chip(RESET) if RESET.is_file() else capture_reset()
            install(RESET, reset)
            for first in READERS:
                install(canonical_path(first), canonical_chip(reset, first, data))
        print(f"Verified {IMAGE} and the 8 KiB chip {chip} with both reader orders")
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        ap.error(str(exc))


if __name__ == "__main__":
    main()
