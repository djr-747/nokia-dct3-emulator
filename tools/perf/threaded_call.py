"""Run the bounded SDL call fixture and extract the media transcript."""
import os
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
FW = ROOT / "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"
ROM4 = ROOT / "firmware/5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls"
FW_HASH = "6dcb794862da4d37faad3173ee02cb277a99317b6599ee15c268edc0ad7eb71e"
OBSERVER = Path(__file__).with_name("threaded_call.gdb")
CLEAN_ENV = {"PATH": os.defpath, "HOME": str(Path.home()), "LC_ALL": "C"}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def logged(log, command, *, env=None, timeout=1200):
    print(f"Running {log.stem} ({log})", flush=True)
    try:
        subprocess.run([ROOT / "tools/cap.sh", "-m", "128", log, "--", *command],
                       env=env, cwd=ROOT, timeout=timeout, check=True)
    except subprocess.CalledProcessError:
        if log.is_file():
            with log.open("rb") as stream:
                stream.seek(max(0, log.stat().st_size - 2500))
                print(stream.read().decode(errors="replace"), file=sys.stderr)
        raise


def one_row(text, prefix):
    rows = [line for line in text.splitlines() if line.startswith(prefix)]
    require(len(rows) == 1, f"Expected one {prefix} record, found {len(rows)}")
    return dict(re.findall(r"([\w-]+)=([^\s]+)", rows[0]))


def call(directory, binary, mode, budget, input_so, pcm, *, observe,
         realtime=False, vsync=False, render_hz=15):
    directory.mkdir()
    prefix = directory / "capture"
    env = dict(CLEAN_ENV, GUI="1", GUICOSIM="1", DSP54_COSIM="1", DSP54_EXEC="threaded",
               DSP54_THREAD_SCHED="parallel", DSP54_THREAD_WINDOW="64", DSP54_JIT="0",
               DSP54_C16_INTRINSIC="1", SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy",
               GUI_RENDERER="software", GUIVSYNC=str(int(vsync)), GUIREALTIME=str(int(realtime)),
               GUI_PERF="1", GUI_RENDER_HZ=str(render_hz), GUIQUITAT=str(budget),
               LCDOUT=str(prefix.with_suffix(".pgm")),
               CAPTURE_PREFIX=str(prefix), DEBUGINFOD_URLS="")
    if mode != "idle":
        env["LD_PRELOAD"] = str(input_so)
    if mode == "file":
        env.update(DSP54_PCMIN_FILE=str(pcm), DSP54_PCMIN_RATE="48000")
    command = [binary, FW, str(budget)]
    if observe:
        command = ["gdb", "-nx", "-q", "-batch", "-return-child-result", "-x", OBSERVER,
                   "--args", *command]
    log = directory / "run.log"
    logged(log, command, env=env)
    require(log.stat().st_size < 4*1024**2, f"Unexpected capture size in {log}")
    text = log.read_text(errors="replace")
    require(one_row(text, "REG-RESULT final")["reset_count"] == "0", f"Reset in {log}")
    if mode == "idle":
        return None
    require(text.count("[sdl-keys] phase=") == 9, f"Missing call input in {log}")
    tch = one_row(text, "[a1-tch] decoded=")
    require(tch["errors"] == "0/0/0" and int(tch["non_silence"]) > 0, f"Bad TCH in {log}")
    chunks = one_row(text, "[dual] chunks=")
    require(int(chunks["chunks"]) > 0 and chunks["experiment"] == "1", f"C16 inactive in {log}")
    media = {"tch": tch}
    if mode == "file":
        audio = one_row(text, "[pcmin-file] input=")
        require(all(audio[key] == "0" for key in
                    ("underflow", "overflow_drop", "latency_drop", "gate_denials"))
                and int(audio["nonzero"]) > 0, f"Bad PCM in {log}")
        media["pcm"] = audio
    return media
