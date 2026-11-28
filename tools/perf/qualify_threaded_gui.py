"""Verify the ROM4 boot and compare steady ROM6 GUI performance and media."""
from bisect import bisect_right
import hashlib
import json

from call_phase import classify
from gui_binary import CALL_SPEECH_FIXTURE, digest
from pgo_qualification import require_qualified
from threaded_call import (CLEAN_ENV, FW, ROM4, ROOT, Path, call,
                           logged, require)


# The public exporter substitutes a redistributable local-peer recording.
# Independent normal and PGO controls pin each fixture's file-fed speech.
FILE_CODEC_HASHES = {
    "217952529201d7f7955cdedf83a56d5c18f141011bb990c5bfcdadef01a05ad4": "731BFB43",
    "7bbb7ff5081baf1baa324940af969cf48019580cc791b5de127b04381fd8a62a": "03729785",
}


def check_boot(work, binary):
    rom4 = work / "rom4.log"
    lcd = work / "rom4.pgm"
    env = dict(CLEAN_ENV, GUI="0", DSP54_COSIM="1", MDILOG="1", LCDOUT=str(lcd),
               RAMWATCH="0x109B7D", RAMWATCHLEN="11", DSP54_PRIVATE_OBS_AUDIT="1",
               DSP54_PRIVATE_MUTATION_AUDIT="1", DSP54_HOST_OBS_AUDIT="1")
    logged(rom4, [binary, ROM4, "50000000"], env=env)
    logged(work / "rom4-check.log", ["python3", ROOT / "tools/guards/check_registration_setup.py",
                                    rom4, "--lcd", lcd, "--steps", "50000000"])
    # Reviewed 10M reference after guest-time flash completion and CTSI latch
    # repair. Inline/exact and C16 on/off match; startup/LCD match the earlier
    # reference. Only the checkout prefix and separate C16 report are removed.
    # Evidence: (boot-reference2).
    reference = "53556b2f16a8c7881419f7bc04fc0a634203d4c423f9a469fc61deabec944405"
    for mode in ("inline", "threaded"):
        for enabled in ("0", "1"):
            log = work / f"rom6-{mode}-{enabled}.log"
            env = dict(CLEAN_ENV, GUI="0", DSP54_COSIM="1", DSP54_EXEC=mode, DSP54_JIT="0",
                       DSP54_THREAD_SCHED="exact", DSP54_C16_INTRINSIC=enabled)
            logged(log, [binary, FW, "10000000"], env=env)
            raw = log.read_bytes()
            report = f"[dual] chunks=0 experiment={enabled}\n".encode()
            require(raw.count(report) == 1, f"Unexpected fallback/intrinsic state in {log}")
            transcript = raw.replace(report, b"").replace(str(FW).encode(), str(FW.relative_to(ROOT)).encode())
            require(hashlib.sha256(transcript).hexdigest() == reference, f"ROM6 boot drift in {log}")


def steady_rows(directory, mode):
    path = directory / "capture.phase.jsonl"
    require(path.stat().st_size < 2*1024**2, f"Unexpected phase capture size: {path}")
    groups = []
    previous = None
    for line in path.read_bytes().splitlines():
        row = json.loads(line)
        require(row.get("phase_source") == "bts_protocol" and isinstance(row.get("facts"), dict),
                f"Missing BTS phase evidence in {path}")
        expected = classify(row["facts"])
        require(all(row.get(key) == expected[key] for key in expected),
                f"BTS phase evidence disagrees with its classification in {path}")
        if row["phase"] != mode:
            previous = None
            continue
        continuous = (previous and row["identity"] == previous["identity"] and
                      row["wall"] > previous["wall"] and row["cycles"] > previous["cycles"])
        if mode == "active" and continuous:
            continuous = row["sequence"] > previous["sequence"] and row["decoded"] > previous["decoded"]
        if not continuous:
            groups.append([])
        groups[-1].append(row)
        previous = row
    require(groups, f"No {mode} phase in {path}")
    return max(groups, key=lambda g: g[-1]["cycles"] - g[0]["cycles"])


def rate(rows, start, stop):
    cycles = [r["cycles"] for r in rows]

    def wall_at(cycle):
        index = min(bisect_right(cycles, cycle) - 1, len(rows) - 2)
        a, b = rows[index:index+2]
        fraction = (cycle - a["cycles"]) / (b["cycles"] - a["cycles"])
        return a["wall"] + (b["wall"] - a["wall"]) * fraction

    return (stop-start) / 13_000_000 / ((wall_at(stop)-wall_at(start)) / 1e9)


def check_pacing(work, candidate, input_so, pcm, expected_media):
    results = {}
    for mode, budget in (("idle", 250_000_000), ("file", 400_000_000)):
        directory = work / f"paced-{mode}"
        media = call(directory, candidate, mode, budget, input_so, pcm,
                     observe=True, realtime=True)
        if mode == "file":
            require(media == expected_media, f"Pacing changed call media in {directory}")
        rows = steady_rows(directory, "idle" if mode == "idle" else "active")
        start, end = rows[0]["cycles"], rows[-1]["cycles"]
        guest_s = (end - start) / 13_000_000
        require(guest_s >= (15 if mode == "idle" else 40), f"Short paced {mode} span")
        speed = rate(rows, start, end)
        intervals = [(b["cycles"]-a["cycles"])/13_000_000 / ((b["wall"]-a["wall"])/1e9)
                     for a, b in zip(rows, rows[1:])]
        results[mode] = dict(guest_s=guest_s, rate=speed,
                             min_interval=min(intervals), max_interval=max(intervals))
        print(f"Paced {mode}: {results[mode]}", flush=True)
    (work / "pacing.json").write_text(json.dumps(results, indent=2) + "\n")
    return results


def check_networked(work, candidate, pcm, *, accept_current_speed=False):
    """Networked MO/MT workloads with measured, disclosed throughput.

    The candidate runs its production network worker against the
    production relay and the scripted peer, in the same
    threaded/parallel/W64 configuration as the other workloads.  Both
    directions must connect through genuine handset key input, and
    the default active-span target is realtime. The explicit current-build
    acceptance preserves all functional checks and records any shortfall. Credentials are
    private test credentials, generated per run and never
    recorded in the results.
    """
    require(b"[gsm-link] enabled" in Path(candidate).read_bytes(),
            "candidate has no Internet link worker; network qualification cannot be skipped")
    from networked_gui import relay_inputs
    relay_inputs(ROOT)
    peer_bin = ROOT / "build/dct3_link_peer"
    require(peer_bin.exists(),
            "networked qualification needs relayd + scripted peer builds")
    from networked_gui import check
    return check(work, candidate, pcm, steady_rows, rate, root=ROOT,
                 accept_current_speed=accept_current_speed)


def qualify(work, normal, candidate, input_so, pcm, *, accept_current_speed=False):
    from pgo_qualification import current_speed_acceptance
    fixture_digest = digest(ROOT / CALL_SPEECH_FIXTURE)
    require(fixture_digest in FILE_CODEC_HASHES,
            f"Unqualified local-peer speech fixture: {fixture_digest}")
    expected_speech = {"file": ("2663", FILE_CODEC_HASHES[fixture_digest]),
                       "ordinary": ("327", "962C19F8")}
    binary_sha256=digest(candidate)
    acceptance=current_speed_acceptance(binary_sha256) if accept_current_speed else None
    check_boot(work, candidate)
    logged(work / "rom4-calls.log", ["python3", ROOT / "tools/guards/check_5110_four_leg.py",
                                    "--out", work, "--binary", candidate])
    results = {}
    for mode, budget in (("idle", 250_000_000), ("file", 400_000_000), ("ordinary", 450_000_000)):
        measured = []
        order = (("normal", normal), ("pgo", candidate))
        if mode == "file":
            order = order[::-1]
        # Each active workload gets two independent optimized calls.
        if mode != "idle":
            order += (("repeat", candidate),)
        for label, binary in order:
            directory = work / f"{mode}-{label}"
            media = call(directory, binary, mode, budget, input_so, pcm, observe=True)
            if mode != "idle":
                tch = media["tch"]
                require((tch["decoded"], tch["codec_hash"]) == expected_speech[mode],
                        f"Speech transcript drift in {directory}")
                if mode == "file":
                    audio = media["pcm"]
                    require((audio["output"], audio["hash"]) == ("544127", "D236611B"),
                            f"PCM transcript drift in {directory}")
            rows = steady_rows(directory, "idle" if mode == "idle" else "active")
            measured.append((label, media, rows))
        require(all(media == measured[0][1] for _, media, _ in measured), f"{mode} media diverged")
        start = max(rows[0]["cycles"] for _, _, rows in measured)
        stop = min(rows[-1]["cycles"] for _, _, rows in measured)
        guest_s = (stop-start) / 13_000_000
        require(guest_s >= (15 if mode == "idle" else 40), f"{mode}: short matched span ({guest_s:.2f}s)")
        rates = {label: rate(rows, start, stop) for label, _, rows in measured}
        results[mode] = dict(guest_s=guest_s, start_cycle=start, stop_cycle=stop,
                             rates=rates, media=measured[0][1])
        (work / "measurements.json").write_text(json.dumps(results, indent=2) + "\n")
        print(mode, rates, flush=True)
    idle = results["idle"]["rates"]
    require(idle["pgo"] >= 0.95*idle["normal"], "Registered idle regressed by more than 5%")
    gains = []
    for mode in ("ordinary", "file"):
        rates = results[mode]["rates"]
        slowest = min(rates["pgo"], rates["repeat"])
        require(acceptance is not None or slowest >= 1.0,
                f"{mode}: optimized calls below real time: {rates}")
        gains.append(slowest / rates["normal"])
    pacing = check_pacing(work, candidate, input_so, pcm, results["file"]["media"])
    for mode, result in pacing.items():
        require(0 < result["rate"] <= 1.01 and (acceptance is not None or result["rate"]>=0.99),
                f"Paced {mode} outside accepted clock limits: {result}")
    network = check_networked(work, candidate, pcm, accept_current_speed=acceptance is not None)
    from networked_gui import check_early_answer
    early_work = work / "early-answer"
    early_work.mkdir(mode=0o700)
    early = check_early_answer(early_work, candidate, pcm, steady_rows, rate, root=ROOT)
    realtime=all(min(results[m]['rates'][k] for k in ('pgo','repeat'))>=1 for m in ('ordinary','file'))
    realtime &= all(0.99<=r['rate']<=1.01 for r in pacing.values())
    realtime &= all(r['rate']>=1 for r in network.values())
    proof = dict(checks=dict(rom4=True, rom4_four_leg=True, rom6=True, matched_active=True, matched_idle=True, network=True,
                             early_mo_answer=True),
                active_throughput_ratio=min(gains), measurements=results, pacing=pacing,
                network=network, early_mo_answer=early, binary_sha256=binary_sha256,
                performance_acceptance=acceptance,realtime_target_met=realtime)
    require_qualified(proof)
    return proof
