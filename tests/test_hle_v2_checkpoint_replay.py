#!/usr/bin/env python3
"""Compare independent continuations of a native HLE v2 checkpoint."""

import argparse
import hashlib
import os
from pathlib import Path
import shlex
import struct
import subprocess

from test_cosim_monitor_determinism import (
    DSP_LAYOUT, canonical_cobba, canonical_mad2, layout_guard, nested_sections, section_map,
)

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"
EEPROM = ROOT / "firmware/3310/NHM-5/nvram/3310-netmonitor-off-nvram.bin"
TEST_RAND = bytes(range(16))
SECTIONS = {"ARM", "MAD2", "COBBA", "DSP", "SIM", "RAM"}


def capture(binary, output, step, manifest, restore=None, profile=None,
            machine_only=False, a51=False):
    output.mkdir()
    scratch = output / "tmp"
    scratch.mkdir()
    snapshot = output / "machine.snap"
    log = output / "run.log"
    env = {
        "PATH": os.environ["PATH"], "HOME": str(Path.home()), "LC_ALL": "C",
        "GUI": "0", "HLE_COLD_BOOT": "1", "GSM_LIVE_PEER": "0",
        "TMPDIR": str(scratch), "ROM6_MANIFEST": str(manifest),
        "LCDOUT": str(output / "final.pgm"),
        "SNAPSHOT_OUT": str(snapshot), "SNAPSHOT_AT": str(step),
        "SNAPSHOT_CONT": "1",
    }
    if a51:
        env.update(MDILOG="1", SIMLOG="1", DSP54_RFMODEL="1", DSP54_RF_BTS="1",
                   BTS_ARFCN="1", SIM_OUT=str(output / "card.d3sim"))
        if not restore:
            # Independently provision the two cold test cells. A resumed
            # machine must already contain the BTS vector and SIM state.
            (scratch / "challenge.bin").write_bytes(TEST_RAND)
            env.update(GSM_BTS_CIPHER="A5/1", REPLAY_BTS_RAND=str(scratch / "challenge.bin"),
                       EEPROM=str(EEPROM))
    if machine_only:
        # A fresh outgoing-call scenario explicitly re-baselines the RF
        # event queue. Keep that external consumer out of all three runs.
        env["GSM_MO_AUTO"] = "0"
    if restore:
        env["SNAPSHOT_IN"] = str(restore)
    elif profile:
        env["SIM_PROFILE"] = profile
    command = [str(ROOT / "tools/cap.sh"), "-m", "32", str(log), "--",
               "timeout", "180", str(binary), str(FIRMWARE), str(step)]
    (output / "command.txt").write_text(shlex.join(
        ["env", "-i", *(f"{k}={v}" for k, v in env.items()), *command]) + "\n")
    result = subprocess.run(command, cwd=ROOT, env=env)
    if result.returncode:
        raise RuntimeError(f"{output.name} exited {result.returncode}, see {log}")
    text = log.read_text(errors="replace")
    if (f"SNAPSHOT OUT {snapshot} @{step} " not in text
            or "DSP backend = event-driven cold loader" not in text
            or "[reset] CATCH" in text or "unmodeled DSP request" in text
            or (restore and f"SNAPSHOT IN {restore} @" not in text)):
        raise RuntimeError(f"{output.name} did not reach the expected checkpoint, see {log}")
    if a51 and not restore:
        (scratch / "challenge.bin").unlink()
    return snapshot, sum(line.startswith("[gsm-mo] armed step=") for line in text.splitlines())


def check_cipher(output, end_at):
    """The checkpoint must predate RUN GSM ALGORITHM and its network response."""
    run = "[sim] APDU CLA=A0 INS=88 "
    if run in (output / "save/run.log").read_text(errors="replace"):
        raise RuntimeError("choose a checkpoint before the authentication command")
    markers = (run + "P1=00 P2=00 P3=10 len=21 : A0 88 00 00 10 " + TEST_RAND.hex(" ").upper(),
               "reason=SRES-VERIFIED-CMC-QUEUED", "reason=CIPHER-COMPLETE-DECODED",
               f"REG-RESULT final verdict=REGISTERED step={end_at} reset_count=0 ")
    baseline = output / "uninterrupted"
    for name in ("uninterrupted", "resume-1", "resume-2"):
        directory = output / name
        text = (directory / "run.log").read_text(errors="replace")
        positions = [text.find(marker) for marker in markers]
        if text.count(run) != 1 or -1 in positions or positions != sorted(positions):
            raise RuntimeError(f"{name} did not complete the expected A5/1 exchange")
        for file in ("card.d3sim", "final.pgm"):
            data = (directory / file).read_bytes()
            if not data or data != (baseline / file).read_bytes():
                raise RuntimeError(f"{name} differs from the cold boot in {file}")
    print("A5/1 replay: PASS (challenge, verification, registration, card and display)")


def stream_state(payload):
    generation = struct.unpack_from("<Q", payload, DSP_LAYOUT["p1_generation"])[0]
    assignment = struct.unpack_from("<I", payload, DSP_LAYOUT["p1_assignment"])[0]
    if struct.unpack_from("<I", payload, DSP_LAYOUT["p1_duplicate"])[0] != assignment:
        raise RuntimeError("RF stream cursor copies disagree")
    return generation, assignment, payload[DSP_LAYOUT["rx_valid"]]


def expected_rf(payload, saved, new_consumer):
    """Predict host notifications in the reference. Never edit a restored payload."""
    endpoint = stream_state(payload)
    generation, assignment, valid = endpoint
    expected = bytearray(payload)
    # cobba_rf_snapshot_load invalidates the old host identity once. A
    # new gsm_mo_call_p1_arm takes a second baseline. Neither wraps to 0.
    for _ in range(1 + new_consumer):
        generation = ((generation + 1) & ((1 << 64) - 1)) or 1
    struct.pack_into("<Q", expected, DSP_LAYOUT["p1_generation"], generation)
    # With the radio continuously idle, a newly attached consumer starts
    # at zero instead of the released assignment's last read position.
    # Never reset an active or advancing stream, or change RF assignments.
    if new_consumer and not valid and assignment and saved == endpoint:
        for key in ("p1_assignment", "p1_duplicate"):
            struct.pack_into("<I", expected, DSP_LAYOUT[key], 0)
    return expected


def snapshot_hashes(path, saved=None, new_consumer=False):
    image = path.read_bytes()
    sections = section_map(image)
    if set(sections) != SECTIONS:
        raise RuntimeError(f"unexpected machine snapshot sections in {path}")
    hashes = {}
    for name, (start, length, version) in sections.items():
        payload = image[start:start + length]
        if name == "MAD2":
            payload = canonical_mad2(payload)
        elif name == "COBBA":
            payload = canonical_cobba(payload)
            if saved is not None:
                payload = expected_rf(payload, saved, new_consumer)
        hashes[name] = (version, hashlib.sha256(payload).hexdigest())
    return hashes


def tray_state(path):
    """Exact card session and unnormalised UART, including active deadlines."""
    image = path.read_bytes()
    sections = section_map(image)
    start, n, _ = sections["MAD2"]
    transport = nested_sections(image, start, n)["SIM"]
    start, n, _ = sections["SIM"]
    card = image[start:start + n]
    start, n, _ = sections["COBBA"]
    return transport, card, stream_state(image[start:start + n])


def check_uart_activity(uart, required):
    def word(field):
        return struct.unpack_from("<H", uart, DSP_LAYOUT["uart_" + field])[0]

    queued = (word("rx_tail") - word("rx_head")) & 0xffff
    staged = (word("rx_stage_tail") - word("rx_stage_head")) & 0xffff
    tx, partial = word("tx_len"), word("apdu_len")
    print(f"Saved UART RX={queued} staged={staged} TX={tx} APDU={partial}", flush=True)
    if required and not (queued or staged or tx or partial):
        raise RuntimeError("the specified checkpoint did not contain an active SIM transfer")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=ROOT / "build/dct3_boot_trace")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--save-at", type=int)
    parser.add_argument("--end-at", type=int)
    parser.add_argument("--manifest", type=Path, help="reuse this ROM6 identity cache")
    parser.add_argument("--sim-profile", choices=("default", "telstra", "optus"))
    parser.add_argument("--machine-only", action="store_true",
                        help="leave automatic outgoing call and SMS scenarios detached")
    parser.add_argument("--require-uart-active", action="store_true",
                        help="fail unless the checkpoint contains bytes in flight")
    parser.add_argument("--a51", action="store_true",
                        help="save before authentication and replay through A5/1 registration")
    args = parser.parse_args()
    if args.save_at is None:
        args.save_at = 18_000_000 if args.a51 else 48_000_000
    if args.end_at is None:
        args.end_at = 72_000_000 if args.a51 else 50_000_000
    if not 0 < args.save_at < args.end_at:
        parser.error("require 0 < --save-at < --end-at")

    output = args.out.resolve()
    output.mkdir(parents=True, exist_ok=True)
    binary = args.binary.resolve()
    manifest = args.manifest.resolve() if args.manifest else output / "identity"
    layout_guard()
    cold = dict(profile=args.sim_profile, machine_only=args.machine_only, a51=args.a51)
    uninterrupted, full_arms = capture(binary, output / "uninterrupted", args.end_at,
                                       manifest, **cold)
    expected_uart, expected_card, _ = tray_state(uninterrupted)
    checkpoint, save_arms = capture(binary, output / "save", args.save_at, manifest, **cold)
    uart, _, saved = tray_state(checkpoint)
    check_uart_activity(uart, args.require_uart_active)
    expected = None
    for number in (1, 2):
        directory = output / f"resume-{number}"
        endpoint, resume_arms = capture(binary, directory, args.end_at, manifest, checkpoint,
                                         machine_only=args.machine_only, a51=args.a51)
        uart, card, _ = tray_state(endpoint)
        if card != expected_card:
            raise RuntimeError(f"{directory.name} SIM differs from uninterrupted run")
        if uart != expected_uart:
            raise RuntimeError(f"{directory.name} SIMI UART differs from uninterrupted run")
        hashes = snapshot_hashes(endpoint)
        extra = save_arms + resume_arms - full_arms
        if extra not in (0, 1) or (args.machine_only and (save_arms or resume_arms or full_arms)):
            raise RuntimeError("unexpected automatic call scenario activation")
        reference = snapshot_hashes(uninterrupted, saved, extra)
        changed = sorted(name for name in SECTIONS if hashes[name] != reference[name])
        if changed:
            raise RuntimeError("uninterrupted execution differs in " + ", ".join(changed))
        (directory / "sections.sha256").write_text("".join(
            f"{name} version={version} {digest}\n"
            for name, (version, digest) in hashes.items()))
        if expected and hashes != expected:
            changed = ", ".join(name for name in hashes if hashes[name] != expected[name])
            raise RuntimeError(f"HLE v2 checkpoint replay diverged in {changed}")
        expected = hashes
    if args.a51:
        check_cipher(output, args.end_at)
    print(f"HLE v2 checkpoint replay: PASS ({args.save_at} -> {args.end_at}, "
          f"two independent continuations, all {len(expected)} canonical sections match, "
          f"SIM and UART match uninterrupted run, RF host notifications={1 + extra})")


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError) as exc:
        raise SystemExit(f"HLE v2 checkpoint replay: FAIL: {exc}") from exc
