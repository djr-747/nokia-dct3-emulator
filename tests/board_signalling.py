#!/usr/bin/env python3
"""Replay stock calls and SMS at the bench boards' clock rates.

Run with tools/safe_run.sh --kind run -- env TMPDIR="$PWD/tmp" \
    python3 -B tests/board_signalling.py
Each handset gets a separate software SIM and local radio peer.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import re
import shutil
import tempfile

from board_boot import EARLY, LATE, ROOT, replay, require

FIX = ROOT / "tests/fixtures"
NSE3 = "firmware/6110/NSE-3/v5.48/Nokia 6110 NSE-3 v5.48 A.fls"
BOARDS = {"6110-r4-intel": NSE3, "8210-r5-sharp": EARLY, "8210-r6-intel": LATE}

CALL = (
    r"mt_call_stage=AUDIO_LOOP", r"state=ready .*mt_call_stage=IDLE",
    r"mo_call_active=1", r"mo_call_state=wait-release-complete",
    r"mo_call_state=wait-channel-release-delivery", r"mo_call_state=wait-disc\b",
    r"mo_call_state=wait-ua-delivery", r"state=ready .*mo_call_state=ready .*mo_pending=0",
)
SMS = (
    r"state=mo-sms ", r"state=mo-sms-loopback ", r"state=ready .*mt_sms_state=26",
    r"state=mt-sms ", r"state=ready .*mt_sms_state=26",
)


def nse3_inputs(root, mode):
    # The NSE-3 keypad and the two soft keys differ from NSM-3.
    # Rebase only the leg starts to the live peer's 13 MHz clock.
    if mode == "call":
        starts = {"mt-call-1": 240000000, "mo-call-1": 500000000}
        actions = {240: "mt-call 12345", 280: "status", 390: "status", 430: "status",
                   530: "status", 740: "status", 970: "status"}
    else:
        starts = {"mo-sms-1": 900000000}
        actions = {1140: "status", 1220: "status", 1290: "status",
                   1300: "mt-sms 12345 HELLO", 1350: "status", 1410: "status"}
    keys = root / f"{mode}.json"
    peer = root / f"{mode}.txt"
    chain = json.loads((FIX / "mixed-chain-10leg-replay-6110.json").read_text())
    keys.write_text(json.dumps([
        dict(cycle=starts[row["leg"]] + row["after"], key=row["key"], hold=row["hold"])
        for row in chain if row["leg"] in starts
    ]))
    peer.write_text("".join(f"{when * 1000000} {event}\n" for when, event in actions.items()))
    return keys, peer


def check(log, name, mode):
    require(log, f"[board] id={name} ", name)
    if ("verdict=LOST_SERVICE" in log or "execution stopped" in log or
            not re.search(r"^REG-RESULT final verdict=REGISTERED .*reset_count=0 .*handset_stable=1",
                          log, re.M)):
        raise RuntimeError(f"{name} {mode} lost service, reset or stopped")
    lines = log.splitlines()
    actions = [line for line in lines if line.startswith("[gsm-live-script] action=")]
    if not actions or any("accepted=1 " not in line for line in actions):
        raise RuntimeError(f"{name} {mode} peer rejected an action")
    peers = iter(line for line in lines if line.startswith("[gsm-live-script] peer "))
    for expected in (CALL if mode == "call" else SMS if mode == "sms" else CALL + SMS):
        if not any(re.search(expected, line) for line in peers):
            raise RuntimeError(f"{name} {mode} stopped before {expected}")
    if mode != "sms" and not re.search(
            r"^\[a1-tch\] decoded=[1-9]\d* .*non_silence=[1-9]\d* .*errors=0/0/0$", log, re.M):
        raise RuntimeError(f"{name} missing error-free speech")
    print(f"{name} {mode} complete, registered with zero resets", flush=True)


def run(root, name, mode):
    options = {}
    if BOARDS[name] == NSE3:
        keys, peer = nse3_inputs(root, mode)
        steps = "530000000"
    else:
        keys, peer = FIX / "8210-v521-rom5-keys.json", FIX / "8210-v521-rom5-peer.txt"
        steps = "465000000"
        if BOARDS[name] == EARLY:
            options["DSP54_RF_CELLS"] = "1:-84"
    if mode != "sms":
        options["GSM_TCH_FISH_FR"] = str(FIX / "gsm-fr-audio/fish.fr")
    log = replay(root, f"{name}-{mode}", ["./build/dct3_boot_trace_gui", BOARDS[name], steps],
                 timeout=900, BOARD=name, DSP54_COSIM="1", GUI="1", GUIQUITAT=steps,
                 GUIREALTIME="0", SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy",
                 GUI_RENDERER="software", REPLAY=str(keys), GSM_LIVE_PEER_SCRIPT=str(peer),
                 **options)
    check(log, name, mode)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board", choices=BOARDS)
    parser.add_argument("--jobs", type=int, choices=range(1, 5), default=1)
    args = parser.parse_args()
    scratch = Path(tempfile.mkdtemp(prefix="board-radio.", dir=os.environ["TMPDIR"])).resolve()
    try:
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            jobs = [pool.submit(run, scratch, board, mode)
                    for board, image in BOARDS.items() if not args.board or board == args.board
                    for mode in (("call", "sms") if image == NSE3 else ("both",))]
            for job in jobs:
                job.result()
    except Exception:
        print(f"Retained replays under {scratch}")
        raise
    else:
        shutil.rmtree(scratch)
