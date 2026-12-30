#!/usr/bin/env python3
"""Test the loopback cable with unmodified service-tool ARM binaries.

Run with tools/safe_run.sh, a disk TMPDIR and --service pointing to a
built tree (build/payload and dist/linux/dct3). Only newly created,
parked virtual handsets are used. Never open an external endpoint.
"""
import argparse
from contextlib import contextmanager
import os
from pathlib import Path
import re
import shutil
import socket
import struct
import subprocess
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
BASE = 0x200000
BOARDS = {1: ("5110", "23"), 2: ("8210", "A1"), 4: ("5210", "A1")}
WRITERS = {
    1: ("00898892", "008988C0"),
    2: ("00898890", "008988C2", "008988F3", "002C4492"),
    4: ("00898896", "008988C4"),
}
READ_ONLY = {
    1: ("00B0004A", "00B00060", "00B00061"),
    2: ("00B00068", "00B000D0", "00B000E8", "00B000EA"),
    4: ("80898896",),
}


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


@contextmanager
def virtual_phone(mib, chip, *, program=b"", gui=False, **extra):
    model, asic = BOARDS[mib]
    tmp = Path(tempfile.mkdtemp(prefix=f"nor-{chip}.", dir=os.environ["TMPDIR"])).resolve()
    image = tmp / "original.fls"
    data = bytearray(b"\xff" * (mib << 20))
    data[:8] = b"hardware"
    data[0xfffc:0x10004] = bytes(8)
    data[-8:] = b"settings"
    if program:
        require(len(program) <= 0xfffc - 0x40, "test program too large")
        data[:4] = bytes.fromhex("20650f59")
        data[0x40:0x40 + len(program)] = program
    image.write_bytes(data)
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    log = tmp / "boot.log"
    env = dict(PATH=os.environ["PATH"], HOME=os.environ["HOME"], LC_ALL="C",
               TMPDIR=str(tmp), FUBU="1", MODEL=model, FLASHPORT=str(port), FLASHWAIT="1",
               SIM_OUT=str(tmp / "sim.swiccfs"), LCDOUT=str(tmp / "lcd.pgm"), GSM_LINK="0",
               EE5110SAVE=str(tmp / "serial.bin"), FLASHCHIP=chip, FLASHASIC=asic, DSP54_COSIM="1")
    runner = "build/dct3_boot_trace"
    if gui:
        runner += "_gui"
        env.update(GUI="1", SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy",
                   GUI_RENDERER="software", GUIAUDIO="0", GUIREALTIME="0", GUIVSYNC="0")
    env.update(extra)
    # A parked GUI does not exit and flush its report until after the test.
    launch = ["stdbuf", "-oL", "-eL", runner] if gui else [runner]
    server = subprocess.Popen(["tools/cap.sh", "-m", "8", log, "--",
                               *launch, image, "100000"], cwd=ROOT, env=env)
    try:
        for _ in range(300):
            require(server.poll() is None, "emulator exited")
            if log.is_file() and f" emu:{port} " in log.read_text(errors="replace"):
                break
            time.sleep(.05)
        else:
            raise RuntimeError("private cable did not start")
        yield tmp, port, data
    except Exception:
        print(f"Retained evidence at {tmp}", flush=True)
        raise
    finally:
        if server.poll() is None:
            server.terminate()
            server.wait(timeout=5)
    shutil.rmtree(tmp)


def exchange(link, command, body=b"", count=0, failure=False):
    def read(n):
        buf = bytearray()
        while len(buf) < n:
            fragment = link.recv(n - len(buf))
            require(fragment, "cable closed")
            buf.extend(fragment)
        return bytes(buf)

    link.sendall(struct.pack(">4sIII", b"D3FP", command, len(body), count) + body)
    magic, status, n, version = struct.unpack(">4sIII", read(16))
    require(magic == b"D3FR" and version == 1 and n <= 16 + 4 + 32 * 4104, "bad header")
    reply = read(n)
    require(status == int(failure), f"cable status {status} {reply[:96]!r}")
    return reply


def reject(service, mib, chip):
    model, asic = BOARDS[mib]
    binary = "bt2-d3fp-61.bin" if mib == 1 else "bt2-d3fp.bin"
    rom = (service / "build/payload" / binary).read_bytes()
    with virtual_phone(mib, chip) as (tmp, port, data):
        with socket.create_connection(("127.0.0.1", port), timeout=15) as link:
            hello = exchange(link, 1).decode().split()
            require(hello == ["D3FP/1", model, asic, chip, str(len(data)), "parked"], hello)
            info = exchange(link, 2, struct.pack(">H", len(rom)) + rom)
            require(len(info) >= 62 and bytes.fromhex(chip) in info[16:], "guest probe")
            # A writer envelope without executable code must be rejected
            # before any RAM transfer, including on a guest-writable LRS13A1.
            envelope = bytearray(4096 + 16 + 4128 + 6)
            envelope[6:10] = b"C3OP"
            envelope[4098:4102] = b"C3B1"
            error = exchange(link, 3, envelope, 24, failure=True)
            require(b"No D3FP/1 writer" in error, error)
        print(f"{model} {chip} guest ID and unsupported writer rejection passed", flush=True)


def roundtrip(service, mib, chip):
    model, _ = BOARDS[mib]
    with virtual_phone(mib, chip) as (tmp, port, data):
        patch, output, log = tmp / "patch.bin", tmp / "saved.fls", tmp / "tool.log"
        patch.write_bytes(b"\x9a\x17\x80\x55")
        cmd = [service / "dist/linux/dct3", "emu-flash", "--port", f"emu:{port}",
               "--model", model, "--stay", "--verify", "--no-lcd", "-o", output,
               "--scope", "raw", "--start", "20fffe", patch]
        subprocess.run([ROOT / "tools/cap.sh", "-m", "8", log, "--", *cmd],
                       cwd=tmp, check=True, timeout=180)
        require(output.with_suffix(".fls.before").read_bytes() == data, "original array")
        data[0xfffe:0x10002] = patch.read_bytes()
        require(output.read_bytes() == data, "wrong program or adjacent bytes")
        jobs = [(int(i), int(a, 16)) for i, a in re.findall(
            r"Emulator batch (\d+)\s+([0-9A-Fa-f]{6})\s", log.read_text(errors="replace"))]
        writes = [a for i, a in jobs if i >= 2]
        require(writes == sorted(writes) and min(writes) < BASE + 65536 <= max(writes), jobs)
        print(f"{model} {chip} two-sector guest write and full readback passed", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--service", type=Path, required=True)
    args = parser.parse_args()
    source = args.service.resolve()
    for size, identifiers in READ_ONLY.items():
        for identifier in identifiers:
            reject(source, size, identifier)
    for size, identifiers in WRITERS.items():
        for identifier in identifiers:
            roundtrip(source, size, identifier)
