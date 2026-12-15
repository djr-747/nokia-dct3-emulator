#!/usr/bin/env python3
"""Replay native registration on fresh SIMs and across SIM persistence boundaries."""

import argparse
import hashlib
import json
import re
import subprocess
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CAP = ROOT / "tools/cap.sh"
CARD_TOOL = ROOT / "build/sim_card"
STEPS = 72_000_000
WARM_REBOOT_AT = 65_000_000
GUI_REBOOT = "=== GUI: warm reboot (PWR / R)"
FIRMWARE = {
    "5110": ROOT / "firmware/5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls",
    "3310": ROOT / "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls",
}
ROM = {"5110": "rom4", "3310": "rom6"}
EEPROM_3310 = ROOT / "firmware/3310/NHM-5/nvram/3310-netmonitor-off-nvram.bin"
CELL_LAI = bytes.fromhex("05 F5 10 00 01")
# A registered card from another LAC in the same PLMN, without an assigned TMSI.
PREVIOUS_LOCI = bytes.fromhex("FF FF FF FF 05 F5 10 00 02 00 00")
APDU = re.compile(r"^\[sim\] APDU CLA=A0 INS=(\w\w).*? : (.*)$")
LOCI_READ = re.compile(r"^\[sim\]  -> SW9000 len=11 : (.*)$")
UPLINK_DCCH = re.compile(r"^\[mdi\].* m2d snd op=1B .* data=([0-9A-F]+) ")


def inspect_boot(lines, gui=False):
    selected = b""
    reading = False
    loci = None
    current_loci = None
    pending_write = None
    update_type = None
    result = "missing registration verdict"
    resets = 0
    reached_gui_cutoff = False
    for line in lines:
        if match := APDU.match(line):
            request = bytes.fromhex(match[2])
            if match[1] == "A4":
                selected = request[5:7]
            reading = selected == b"\x6f\x7e" and request == b"\xa0\xb0\0\0\x0b"
            pending_write = None
            if selected == b"\x6f\x7e" and match[1] == "D6" and len(request) >= 5:
                offset = int.from_bytes(request[2:4], "big")
                if len(request) == 5 + request[4] and offset + request[4] <= 11:
                    pending_write = offset, request[5:]
        if edge := LOCI_READ.match(line):
            if reading and loci is None:
                record = bytes.fromhex(edge[1])
                if len(record) == 11:
                    loci = record
                    current_loci = bytearray(record)
            reading = False
        if pending_write and current_loci is not None and line.startswith("[sim]  -> SW9000 len=0"):
            offset, data = pending_write
            current_loci[offset:offset + len(data)] = data
            pending_write = None
        if line.startswith("REG-RESULT final "):
            result = line.removeprefix("REG-RESULT final ")
        if line.startswith("REG-BARRIER kind=reset "):
            resets += 1
        if match := re.match(r"^\[gui\] GUIQUITAT reached @step (\d+)", line):
            reached_gui_cutoff = int(match[1]) >= STEPS
        if update_type is None and (uplink := UPLINK_DCCH.match(line)):
            data = bytes.fromhex(uplink[1])
            # Two MDI bytes precede the LAPDm header. Skip non-SABM blocks.
            if (len(data) >= 8 and data[3] & 0xEF == 0x2F
                    and data[5] & 0x0F == 0x05 and data[6] == 0x08):
                update_type = data[7] & 3
    fields = dict(re.findall(r"(\w+)=(\S+)", result))
    reached_cutoff = reached_gui_cutoff if gui else (fields.get("early_stop") == "0"
                                                     and fields.get("step") == str(STEPS))
    registered = (fields.get("verdict") == "REGISTERED" and fields.get("reset_count") == "0"
                  and fields.get("handset_stable") == "1" and reached_cutoff)
    return loci, result, registered and resets == 0, update_type, current_loci


def has_backend(text, model, backend):
    mdi_backend = "cosim" if backend == "cosim" else "hle"
    return (f"backend={mdi_backend} model={model} rom={ROM[model]}" in text
            and (backend == "cosim" or "DSP backend = event-driven cold loader" in text))


def run_case(args, model, backend, case, out, card=None, export=None):
    prefix = out / f"{case}-{backend}"
    log = prefix.with_suffix(".log")
    env = {
        "PATH": "/usr/bin:/bin", "HOME": str(Path.home()), "LANG": "C.UTF-8",
        "GUI": "0", "MDILOG": "1", "SIMLOG": "1", "GSM_LIVE_PEER": "0",
        "DSP54_RFMODEL": "1", "DSP54_RF_BTS": "1", "GSM_BTS_CIPHER": "A5/0",
        "BTS_ARFCN": "1",
        "LCDOUT": str(prefix.with_suffix(".pgm")),
    }
    if model == "3310":
        env["EEPROM"] = str(EEPROM_3310)
        env["ROM6_MANIFEST"] = str(out / "rom6-identity")
    if backend == "cosim":
        env.update(DSP54_COSIM="1", DSP54_EXEC="threaded", DSP54_THREAD_SCHED="parallel",
                   DSP54_THREAD_WINDOW="64", DSP54_PRIVATE_OBS="1")
        if model == "3310":
            env.update(DSP54_IMAGE=str(args.rom6_image), DSP54_RATIO_NUM="7", DSP54_RATIO_DEN="2")
    else:
        env["HLE_COLD_BOOT"] = "1"
    if case == "warm":
        env.update(GUI="1", GUICOSIM="1", GUIHEADLESS="1", GUIREALTIME="0",
                   SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy", GUIPWRHOLD="0",
                   GUIREBOOTAT=str(WARM_REBOOT_AT), GUIQUITAT=str(STEPS))
    if card is not None:
        env["SIM_IN"] = str(card)
    if export is not None:
        env["SIM_OUT"] = str(export)
    command = [str(CAP), "-m", "12", str(log), "--", str(args.binary), str(FIRMWARE[model]), str(STEPS)]
    prefix.with_suffix(".json").write_text(json.dumps({"argv": command, "env": env}, indent=2) + "\n")
    status = subprocess.run(command, env=env, cwd=ROOT, check=False, timeout=600).returncode
    if not log.is_file():
        print(f"{model} {case} {backend} exit={status} missing capture {log}", flush=True)
        return None, False
    if case == "warm":
        return inspect_warm_case(model, backend, log, status)
    text = log.read_text()
    loci, verdict, registered, update_type, written_loci = inspect_boot(text.splitlines())
    expected_update_type = 2 if case == "saved" else 0
    print(f"{model} {case} {backend} exit={status} EF_LOCI={loci.hex() if loci else 'missing'} "
          f"update_type={update_type} expected={expected_update_type} {verdict}", flush=True)
    passed = (status == 0 and registered and update_type == expected_update_type
              and has_backend(text, model, backend))
    if case == "changed-lai":
        print(f"{model} {backend} final_EF_LOCI={written_loci.hex() if written_loci else 'missing'}",
              flush=True)
        passed = (passed and loci == PREVIOUS_LOCI and written_loci is not None
                  and written_loci[4:9] == CELL_LAI and written_loci[-1] & 7 == 0)
    return loci, passed


def inspect_warm_case(model, backend, log, status):
    text = log.read_text()
    if text.count(GUI_REBOOT) != 1:
        print(f"{model} warm {backend} exit={status} expected one GUI reboot", flush=True)
        return None, False
    before, after = text.split(GUI_REBOOT)
    fresh_loci, _, _, fresh_update, written_loci = inspect_boot(before.splitlines())
    saved_loci, verdict, registered, saved_update, _ = inspect_boot(after.splitlines(), gui=True)
    fresh_registered = re.search(r"^REG-RESULT verdict=REGISTERED .* reset_count=0\b", before, re.M)
    fresh_reset = re.search(r"^REG-BARRIER kind=reset ", before, re.M)
    print(f"{model} warm {backend} exit={status} first_EF_LOCI={fresh_loci.hex() if fresh_loci else 'missing'} "
          f"reboot_EF_LOCI={saved_loci.hex() if saved_loci else 'missing'} "
          f"update_types={fresh_update}/{saved_update} {verdict}", flush=True)
    passed = (status == 0 and fresh_registered and not fresh_reset and registered
              and fresh_update == 0 and saved_update == 2 and fresh_loci is not None
              and fresh_loci[-1] & 7 != 0 and saved_loci is not None and saved_loci == written_loci
              and saved_loci[4:9] == CELL_LAI and saved_loci[-1] & 7 == 0
              and has_backend(before, model, backend) and has_backend(after, model, backend))
    return saved_loci, bool(passed)


def create_changed_lai_fixture(path):
    source = path.with_name("blank.d3sim")
    subprocess.run([CARD_TOOL, "new", "default", source], check=True)
    for df in ("7F20", "7F21", "7F40"):
        output = path if df == "7F40" else path.with_name(f"loci-{df}.d3sim")
        subprocess.run([CARD_TOOL, "set-binary", source, f"{df}/6F7E",
                        PREVIOUS_LOCI.hex(), output], check=True)
        source = output


def record_inputs(out, inputs):
    (out / "inputs.sha256").write_text("".join(
        f"{hashlib.sha256(path.read_bytes()).hexdigest()}  {path}\n" for path in inputs))


def check_profile(args, model, out):
    out.mkdir()
    inputs = [args.binary, FIRMWARE[model]]
    if model == "3310":
        inputs.extend((args.rom6_image, EEPROM_3310, ROOT / "firmware/dsp/rom6/program.be16"))
        (out / "rom6-identity").mkdir()
    else:
        inputs.extend(ROOT / "firmware/dsp/rom4" / name for name in ("program.be16", "drom.txt"))
    for path in inputs:
        if not path.is_file():
            print(f"{model} missing input {path}", flush=True)
            return False
    if args.warm:
        record_inputs(out, inputs)
        cosim_loci, cosim_ok = run_case(args, model, "cosim", "warm", out)
        event_loci, event_ok = run_case(args, model, "event", "warm", out)
        return cosim_ok and event_ok and cosim_loci == event_loci
    if args.changed_lai:
        inputs.append(CARD_TOOL)
        fixture = out / "previous-lai.d3sim"
        create_changed_lai_fixture(fixture)
        record_inputs(out, [*inputs, fixture])
        _, cosim_ok = run_case(args, model, "cosim", "changed-lai", out, card=fixture)
        _, event_ok = run_case(args, model, "event", "changed-lai", out, card=fixture)
        return cosim_ok and event_ok
    seed = out / "registered-card.d3sim"
    fresh_cosim, cosim_ok = run_case(args, model, "cosim", "fresh", out, export=seed)
    fresh_event, event_ok = run_case(args, model, "event", "fresh", out)
    fresh_ok = (cosim_ok and event_ok and fresh_cosim is not None and fresh_cosim == fresh_event
                and fresh_cosim[-1] & 7 != 0)
    if not cosim_ok or not seed.is_file():
        print(f"{model} saved cases require a card from successful stock registration", flush=True)
        return False
    inputs.append(seed)
    record_inputs(out, inputs)
    saved_cosim, cosim_ok = run_case(args, model, "cosim", "saved", out, card=seed)
    saved_event, event_ok = run_case(args, model, "event", "saved", out, card=seed)
    saved_ok = (cosim_ok and event_ok and saved_cosim is not None and saved_cosim == saved_event
                and saved_cosim[4:9] == CELL_LAI and saved_cosim[-1] & 7 == 0)
    return fresh_ok and saved_ok


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path, help="new evidence directory")
    parser.add_argument("--model", choices=FIRMWARE, action="append", help="default: 5110 and 3310")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--warm", action="store_true", help="check registration across a GUI warm reboot")
    mode.add_argument("--changed-lai", action="store_true", help="check registration with a different saved LAI")
    parser.add_argument("--binary", type=Path, default=ROOT / "build/dct3_boot_trace_gui")
    parser.add_argument("--rom6-image", type=Path, default=ROOT / "build/rom6_full_stitched.bin")
    args = parser.parse_args()
    args.binary = args.binary.resolve()
    args.rom6_image = args.rom6_image.resolve()
    args.out = args.out.resolve()
    args.out.mkdir(parents=True)
    outcomes = [check_profile(args, model, args.out / model) for model in args.model or FIRMWARE]
    return 0 if all(outcomes) else 1


if __name__ == "__main__":
    raise SystemExit(main())
