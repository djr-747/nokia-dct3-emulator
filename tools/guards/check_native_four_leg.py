"""Exercise both native DSP backends with the reference four-leg key replays."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import subprocess

ROOT = Path(__file__).resolve().parents[2]
FIXTURES = ROOT / "tests/fixtures"
CASES = {
    "3310": (
        "3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls",
        "mixed-chain-4leg-replay-3310.json",
        "rom6",
        "0",
        26,
    ),
    "6150": (
        "6150/NSM-1/v5.23/Nokia 6150 NSM-1 v5.23 A.fls",
        "mixed-chain-10leg-replay-6150.json",
        "rom4",
        "70000000",
        36,
    ),
}
LEGS = ("mt-call-1", "mo-call-1", "mo-sms-1", "mt-sms-1")
SMS_TEXT = {"t9": "Hello", "multitap": "HELLO"}


def load_mo_sms_segment(path):
    keys = json.loads(path.read_text())
    if not isinstance(keys, list) or not keys:
        raise ValueError(f"{path}: expected a nonempty MO SMS key array")
    previous_release = 0
    for index, event in enumerate(keys, 1):
        if not isinstance(event, dict) or event.get("leg") != "mo-sms-1":
            raise ValueError(f"{path}: key {index} must belong to mo-sms-1")
        after, hold, key = (event.get(field) for field in ("after", "hold", "key"))
        if (type(after) is not int or type(hold) is not int
                or after < previous_release or hold <= 0
                or not isinstance(key, str) or not key):
            raise ValueError(f"{path}: invalid or overlapping MO SMS key {index}")
        previous_release = after + hold
    return keys


def prepare(model, output, mo_sms=None):
    firmware, source, rom, page_after, count = CASES[model]
    fixture = FIXTURES / source
    keys = json.loads(fixture.read_text())
    if model == "3310":
        # C and menu actions after network clear can reopen a channel before
        # the SMS handoff. Keep the dial sequence through the first Soft1.
        dial = next(key["after"] for key in keys
                    if key["leg"] == "mo-call-1" and key["key"] == "soft1")
        keys = [key for key in keys
                if key["leg"] != "mo-call-1" or key["after"] <= dial]
    else:
        keys = [key for key in keys if key["leg"] in LEGS]
    if len(keys) != count:
        raise ValueError(f"{model} replay has {len(keys)} keys, expected {count}")
    sources = (fixture,)
    entry = None
    if mo_sms:
        entry, segment = mo_sms
        first = next(index for index, key in enumerate(keys) if key["leg"] == "mo-sms-1")
        keys = keys[:first] + load_mo_sms_segment(segment) + [
            key for key in keys[first:] if key["leg"] != "mo-sms-1"
        ]
        count = len(keys)
        sources += (segment,)
    replay = output / f"{model}.replay.json"
    replay.write_text(json.dumps(keys, indent=2) + "\n")
    return ROOT / "firmware" / firmware, rom, page_after, count, sources, replay, entry


def check(binary, output, model, backend, inputs, sim_profile="default"):
    firmware, rom, page_after, count, sources, replay, entry = inputs
    directory = output / f"{model}-{backend}"
    directory.mkdir()
    scratch = directory / "tmp"
    scratch.mkdir()
    log = directory / "run.log"
    env = {
        "PATH": os.environ["PATH"], "HOME": str(Path.home()), "LC_ALL": "C",
        "GUI": "0", "TMPDIR": str(scratch), "MDILOG": "1",
        "REPLAY": str(replay), "LCDOUT": str(directory / "final.pgm"),
        "GSM_MIXED_CHAIN": "1", "GSM_LIVE_PEER": "0",
        "GSM_CALL_MO_NETWORK_CLEAR": "1", "GSM_BTS_CIPHER": "A5/0",
        "GSM_CALL_P1_AFTER": page_after, "SIM_PROFILE": sim_profile,
    }
    if backend == "stock":
        env.update(DSP54_COSIM="1", DSP54_RFMODEL="1", DSP54_RF_BTS="1",
                   DSP54_EXEC="threaded", DSP54_THREAD_SCHED="parallel",
                   DSP54_THREAD_WINDOW="64")
    else:
        env.update(HLE_COLD_BOOT="1")
    image = ROOT / "firmware/dsp" / rom / "program.be16"
    env["DSP54_IMAGE"] = str(image)
    if entry:
        env["GSM_MO_SMS_ENTRY"] = entry
    cmd = [ROOT / "tools/cap.sh", "-m", "32", log, "--", "timeout", "12m",
           binary, firmware, "500000000"]
    command = ["env", "-i", *(f"{key}={value}" for key, value in env.items()),
               *map(str, cmd)]
    (directory / "command.txt").write_text(shlex.join(command) + "\n")
    with (directory / "inputs.sha256").open("w") as manifest:
        for path in (binary, firmware, image, *sources, replay):
            with path.open("rb") as stream:
                digest = hashlib.file_digest(stream, "sha256").hexdigest()
            manifest.write(f"{digest}  {path}\n")
    result = subprocess.run(cmd, cwd=ROOT, env=env)
    if result.returncode:
        raise RuntimeError(f"{model} {backend} exited {result.returncode}, see {log}")
    capture = log.read_text(errors="replace")
    if entry and f"fixture=stock-UI/12345/{SMS_TEXT[entry]}/" not in capture:
        raise RuntimeError(f"{model} {backend} did not select the {entry} SMS fixture, see {log}")
    backend_line = "DSP backend = C54x" if backend == "stock" else (
        "DSP backend = event-driven cold loader")
    verdict = f"[gsm-mixed] FINAL VERDICT=PASS transitions=4 replay={count}/{count}"
    if (backend_line not in capture or verdict not in capture
            or not re.search(r"^REG-RESULT final verdict=REGISTERED .*reset_count=0 ",
                             capture, re.MULTILINE)):
        raise RuntimeError(f"{model} {backend} four-leg check failed, see {log}")
    return f"{model} {backend} passed all four legs ({count} keys)"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--binary", required=True, type=Path)
    parser.add_argument("--jobs", type=int, choices=range(1, 5), default=4)
    parser.add_argument("--sim-profile", choices=("default", "optus", "telstra"), default="default",
                        help="SIM to provision for all four calls and SMS replays")
    parser.add_argument("--mo-sms", action="append", nargs=3, default=[],
                        metavar=("MODEL", "ENTRY", "KEYS_JSON"),
                        help="replace a model's MO SMS leg using t9 or multitap")
    args = parser.parse_args()
    overrides = {}
    for model, entry, path in args.mo_sms:
        if model not in CASES or entry not in SMS_TEXT or model in overrides:
            parser.error("--mo-sms requires a unique model (3310 or 6150) and t9 or multitap")
        overrides[model] = (entry, Path(path).resolve())
    output = args.out.resolve()
    output.mkdir(parents=True, exist_ok=True)
    binary = args.binary.resolve()
    fixtures = {model: prepare(model, output, overrides.get(model)) for model in CASES}
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        jobs = [
            pool.submit(check, binary, output, model, backend, inputs, args.sim_profile)
            for model, inputs in fixtures.items()
            for backend in ("stock", "event")
        ]
        for job in jobs:
            print(job.result())


if __name__ == "__main__":
    main()
