"""Native stop and trace checks on 3310 NHM-5 v5.79 and 5110 NSE-1 v5.30."""
import os
from pathlib import Path
import tempfile

from board_boot import replay, require

FIRMWARE = "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"
COMMAND = ["./build/dct3_test_native_stops", FIRMWARE, "10000"]


def check(root):
    for mode, status, reason in (
        ("plain", 0, "budget reached"),
        ("firmware", 0, "budget reached"),
        ("off", 0, "powered off"),
        ("fault", 0, "harness fault"),
        ("dsp", 2, "HLE v2 halted on an unmodeled DSP request"),
        ("reset", 0, "budget reached"),
        ("invalid", 2, None),
    ):
        options = {"BTS_SECOND_ARFCN": "2"} if mode == "reset" else {}
        if mode == "plain":
            options.update(DIFFTRACE="1", DIFFTRACE_LO="0", DIFFTRACE_HI="1")
        log = replay(root, mode, COMMAND, expected=status, DSP54_COSIM="1",
                     DSP54_EXEC="inline", TEST_NATIVE_STOP=mode, **options)
        require(log, f"[stop-test] {mode} at step 3000", mode)
        if reason:
            require(log, f"=== stopped: {reason} ===", mode)
        else:
            require(log, "warm reset request rejected by machine lifecycle", mode)
            assert "=== stopped:" not in log
        assert log.count("[stop-test] fault report") == int(mode == "fault"), mode
        assert log.count("warm reset complete") == int(mode == "reset"), mode
        boots = [line for line in log.splitlines() if line.startswith("[arm-boot] ")]
        paths = ("[arm-boot] supplied boot ROM (firmware/bootrom/bootrom.bin)",
                 "[arm-boot] synthetic boot ROM (built-in MAD reset program)")
        selected = [line for line in boots if line in paths]
        count = 1 + int(mode == "reset")
        assert len(selected) == count and len(set(selected)) == 1, (mode, boots)
        assert log.count("reset vector : 0x00000000 (ARM, BE)") == count, mode
        assert log.count("flash target : 0x00200040 (ARM, BE)") == count, mode
        assert log.count("=== flash entry (disassembly) ===") == 1, mode
        assert "  entry  :" not in log and "=== boot entry ===" not in log, mode
        if mode == "plain":
            assert log.index(selected[0]) < log.index("=== execution ===") < log.index("DIFFTRACE row 0 ")
        if mode == "reset":
            require(log, "[stop-test] fixed network time after reset", mode)
            for step in (3000, 3001):
                require(log, f"[stop-test] scan carrier=2 step={step}", mode)
    print("Native stop and warm reset outcomes passed")


def check_checkpoint(root):
    out = root / "children"
    log = replay(root, "checkpoint", [*COMMAND[:-1], "2000000"],
                 DSP54_COSIM="1", DSP54_EXEC="inline", DSP54_RATIO_NUM="7",
                 DSP54_RATIO_DEN="2", REPLAY="1", REPLAY_AT="1000000",
                 REPLAY_AFTER="1500000", REPLAY_RUNS="2", REPLAY_OUTDIR=str(out))
    require(log, "REPLAY: DETERMINISTIC (2 identical full-visible-state hashes)", "fork")
    rows = [(out / f"run_{i:03}.txt").read_text().split(" ", 1)[1] for i in range(2)]
    assert rows[0] == rows[1], rows
    assert "irq=0 fiq=0" not in rows[0] and "reset=0" in rows[0], rows
    print("Native firmware observations and forked continuation passed")


def check_replay_lcd(root):
    keys = '[{"key":"menu","step":1000000,"hold":60000}]'
    command = [*COMMAND[:-1], "1500000"]
    out = root / "frames"
    out.mkdir()
    opts = dict(REPLAY=keys, REPLAYSHOT="1")
    log = replay(root, "shot", command, REPLAY_OUTDIR=str(out), **opts)
    require(log, "REPLAY-LCD: state BEFORE key #0 'menu'", "replay shot")
    header = b"P5\n84 48\n255\n"
    frame = (out / "lcd_ks00.pgm").read_bytes()
    assert frame.startswith(header) and len(frame) == len(header) + 84 * 48
    log = replay(root, "shot-error", command, expected=2,
                 REPLAY_OUTDIR=str(out / "missing"), **opts)
    require(log, "=== stopped: cannot save replay LCD frame ===", "missing directory")
    print("Native pre-key LCD capture and output error passed")


def check_string_probe(root):
    for mode in ("narrow", "wide", "reset"):
        name = "strings-" + mode
        log = replay(root, name, [*COMMAND[:-1], "12000"], DSP54_COSIM="1",
                     DSP54_EXEC="inline", TEST_NATIVE_STOP=name, GETSTR="1", GETSTRN="1")
        strings = [line for line in log.splitlines() if line.startswith("[getstr")]
        if mode == "reset":
            require(log, "warm reset complete", name)
            assert not strings, strings
        else:
            tag = "[getstrw]" if mode == "wide" else "[getstr ]"
            assert len(strings) == 1 and strings[0].startswith(tag), strings
            assert 'caller=20014D -> "' in strings[0]
    print("Native narrow, wide and interrupted string lookups passed")


def check_overrides(root):
    for name, options in (
        ("POKE", dict(POKE="bad-list", POKEAFTER="100000")),
        ("POKEAFTER", dict(POKE="1=1", POKEAFTER="oops")),
        ("IRQINJECT", dict(IRQINJECT="1,not-a-period")),
    ):
        log = replay(root, name, COMMAND, expected=2, DSP54_COSIM="1",
                     DSP54_EXEC="inline", **options)
        require(log, f"invalid {name}", name)
        assert "=== stopped:" not in log and "forced each step" not in log
    print("Native malformed diagnostic commands rejected before execution")


def check_scenario_admission(root):
    # No peer owns the stream. Conflicting adapters and incomplete
    # options must be rejected before guest execution.
    for name, options, reason in (
        ("two-calls", dict(GSM_CALL_MO="1", GSM_CALL_P1="1"), "mutually exclusive"),
        ("two-texts", dict(GSM_MT_SMS="1", GSM_MO_SMS="1"), "mutually exclusive"),
        ("timestamp", dict(GSM_MT_SMS="1", GSM_MT_SMS_SCTS="1,2,3"), "seven octets"),
        ("rp-cause", dict(GSM_MO_SMS="1", GSM_MO_SMS_RP_CAUSE="42"), "RP-error outcome"),
        ("delay", dict(GSM_SMS_LOOPBACK_DELAY_FRAMES="1020"), "requires GSM_SMS_LOOPBACK"),
        ("loopback", dict(GSM_SMS_LOOPBACK="1", GSM_MT_SMS_AFTER="1"), "MT arming"),
    ):
        log = replay(root, name, COMMAND, expected=2, DSP54_COSIM="1",
                     DSP54_EXEC="inline", GSM_LIVE_PEER="0", **options)
        require(log, reason, name)
        assert "=== execution ===" not in log
    print("Native scenario ownership and admission checks passed")


def check_call_options(root):
    for knob in ("CALLR0LIST", "CALLFNLIST"):
        log = replay(root, knob, COMMAND, expected=2, DSP54_COSIM="1",
                     DSP54_EXEC="inline", **{knob: "1,nope"})
        require(log, "invalid CALLR0LIST or CALLFNLIST", knob)
        assert "CALL[" not in log
    print("Native malformed call lists rejected before execution")


def check_ram_writer(root):
    # The same store must be attributed with and without a branch ring,
    # even when the EDGES recording window ends before the store.
    firmware = "firmware/5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls"
    command = [COMMAND[0], firmware, "20000"]
    for tag, extra in (("alone", {}), ("edges", {"EDGES": "8", "EDGE_TO": "152"})):
        log = replay(root, "writer-" + tag, command, DSP54_COSIM="1", DSP54_EXEC="inline",
                     RAMWATCH="0x109B87", RAMWATCHLEN="1", RAMWATCHFROM="16962", **extra)
        writes = [line for line in log.splitlines() if line.startswith("[ramw]")]
        assert len(writes) == 1, writes
        assert writes[0].startswith("[ramw] [00109B87] 00 -> 28  at PC=00200146 "), writes
        assert writes[0].endswith("(step 16962)"), writes
    print("Native RAM writer attribution with and without EDGES passed")


def check_pc_probes(root):
    opts = dict(DSP54_COSIM="1", DSP54_EXEC="inline", EDGE_TO="152",
                TRACEFROM="0x200040", TRACEN="6")
    log = replay(root, "edges", COMMAND, EDGES="64", **opts)
    lines = log.splitlines()
    hits = [line for line in lines if line.startswith("[irq2]")]
    assert len(hits) == 6 and hits[0] == "[irq2] 200040"
    assert log.count("[trc] >>> hit") == 1
    edges = [line for line in lines if "   (lr=" in line]
    assert 5 < len(edges) < 64
    for capacity in (1, 5):
        tail = replay(root, f"edges-{capacity}", COMMAND, EDGES=str(capacity), **opts)
        assert [line for line in tail.splitlines() if "   (lr=" in line] == edges[-capacity:]
    empty = replay(root, "edges-empty", COMMAND, EDGES="3", EDGE_FROM="153",
                   **dict(opts, TRACEN="0"))
    assert "=== control-flow edges (last 0) ===" in empty
    assert "[irq2]" not in empty and "[trc] >>> hit" in empty
    print("Native PC trigger and edge windows passed")


def check_scenario_restart(root):
    # A machine-only image can seed independent host scenarios. Stop again
    # before registration so these tests never need to dial or page.
    before, after = root / "source.snap", root / "resumed.snap"
    options = dict(DSP54_COSIM="1", DSP54_EXEC="inline", GSM_LIVE_PEER="0")
    log = replay(root, "scenario-source", COMMAND, SNAPSHOT_AT="3000",
                 SNAPSHOT_OUT=str(before), **options)
    require(log, "SNAPSHOT OUT complete — exiting at step 3000 ", "scenario-source")
    for mode, observers in (
        ("GSM_MIXED_CHAIN", ["gsm-sms", "gsm-mo-sms", "gsm-call", "gsm-mo"]),
        ("GSM_SMS_LOOPBACK", ["gsm-sms", "gsm-mo-sms", "gsm-loopback"]),
    ):
        log = replay(root, mode, COMMAND, SNAPSHOT_IN=str(before), SNAPSHOT_AT="4000",
                     SNAPSHOT_OUT=str(after), **options, **{mode: "1"})
        require(log, f"SNAPSHOT IN {before} @3000 restored", mode)
        require(log, "SNAPSHOT OUT complete — exiting at step 4000 ", mode)
        fresh = [line.split("]", 1)[0][1:] for line in log.splitlines()
                 if "] snapshot resume: fresh " in line]
        assert fresh == observers, (mode, fresh)
        after.unlink()
    before.unlink()
    print("Native scenario restart and absolute snapshot deadlines passed")


def check_snapshot_errors(root):
    # SNAPSHOT_CONT applies to successful writes only. A bad input must
    # also stop before the first instruction can run on the wrong state.
    blocked = root / "regular-file"
    blocked.write_bytes(b"original")
    options = dict(DSP54_COSIM="1", DSP54_EXEC="inline", TEST_NATIVE_STOP="plain")
    for name, request in (
        ("bad-save", dict(SNAPSHOT_OUT=str(blocked / "image"), SNAPSHOT_AT="1",
                          SNAPSHOT_CONT="1")),
        ("bad-load", dict(SNAPSHOT_IN=str(blocked))),
    ):
        log = replay(root, name, COMMAND, expected=2, **options, **request)
        assert "[stop-test]" not in log and "SNAPSHOT OUT complete" not in log
        assert "[arm-boot] snapshot resume" not in log
        assert blocked.read_bytes() == b"original"
    print("Native snapshot failures stop before continuation")


def check_trace_window(root):
    # Use the first two real interrupt deliveries to find the boundary.
    command = [*COMMAND[:-1], "2000000"]
    opts = dict(DSP54_COSIM="1", DSP54_EXEC="inline", CFTRACE="1", INTFIRE="1",
                CFTRACE_CAP="8", INTFIRE_CAP="2")
    log = replay(root, "trace-early", command, CFTRACE_UNTIL="1", **opts)
    fires = [line for line in log.splitlines() if line.startswith("[int]")]
    assert len(fires) == 2
    first, second = (int(line.rsplit("@", 1)[1]) for line in fires)
    assert 1 < first < second
    assert all(int(line.rsplit("@", 1)[1]) <= 1
               for line in log.splitlines() if line.startswith("[cf]"))
    # A snapshot records the completed instruction, including vector entry.
    # Observe the next 32 instructions both live and after a fresh restore.
    resume = first + 1
    snapshot = root / "interrupt.snap"
    window = dict(DIFFTRACE="1", DIFFTRACE_LO=str(resume), DIFFTRACE_HI=str(resume + 31))
    log = replay(root, "trace-inclusive", command, CFTRACE_AFTER=str(first),
                 CFTRACE_UNTIL=str(first), SNAPSHOT_AT=str(resume),
                 SNAPSHOT_OUT=str(snapshot), SNAPSHOT_CONT="1", **opts, **window)
    assert [line for line in log.splitlines() if line.startswith("[int]")] == fires
    events = [line for line in log.splitlines() if line.startswith("[cf]")]
    assert any(line.startswith(("[cf] IRQ", "[cf] FIQ")) for line in events)
    assert all(line.endswith(f"@{first}") for line in events)
    restored = replay(root, "trace-restored", [*command[:-1], str(resume + 32)],
                      SNAPSHOT_IN=str(snapshot), **opts, **window)
    require(restored, f"[arm-boot] snapshot resume at step {resume}", "trace-restored")
    assert "reset vector :" not in restored and "=== flash entry" not in restored
    live = [line for line in log.splitlines() if line.startswith("DIFFTRACE row ")]
    assert len(live) == 32 and live[0].startswith(f"DIFFTRACE row {resume} ")
    mode = int(live[0].split("cpsr=")[1].split()[0], 16) & 0x1F
    assert mode == (0x11 if fires[0].startswith("[int] FIQ") else 0x12)
    assert [line for line in restored.splitlines() if line.startswith("DIFFTRACE row ")] == live
    print("Native branch and interrupt trace limits and vector restore passed")


def check_io_probes(root):
    options = dict(DSP54_COSIM="1", DSP54_EXEC="inline")
    quiet = replay(root, "io-default", COMMAND, **options)
    assert "=== peripheral histogram ===" not in quiet
    observed = replay(root, "io-observe", COMMAND, **options, IOHIST="1", MBUSLOG="1",
                      SREAD="0x10000", SREADLEN="0xf0000", WRWATCH="0x2000a", WRWATCH_MAX="1")
    require(observed, "=== peripheral histogram ===", "io-observe")
    require(observed, "0002000A : r=0       w=1       last=000000FF", "io-observe")
    require(observed, "[wrw] WR [2000A]", "io-observe")
    assert observed.count("[mbus]") == 1
    assert observed.count("[sread]") == 2
    print("Native opt-in I/O histogram, read stack, write watch and MBUS cap passed")


def check_regions(root):
    opts = dict(DSP54_COSIM="1", DSP54_EXEC="inline")
    display = replay(root, "region", COMMAND, RAMDUMP="0x100000,17", **opts)
    require(display, "=== RAMDUMP 0x100000..0x100011 ===", "region")
    rows = [line.split() for line in display.splitlines()
            if line.startswith(("  100000:", "  100010:"))]
    assert [len(row) for row in rows] == [17, 2]
    for name, arg in (("dated", "20261229-run.ram"), ("path", "123,notes/ram")):
        log = replay(root, name, COMMAND, RAMDUMP=arg, **opts)
        assert "=== RAMDUMP 0x" not in log
    for length in ("0xffffffff", "4294967297", "-1", "16777217"):
        log = replay(root, length, COMMAND, RAMDUMP=f"0,{length}", **opts)
        require(log, "[ramdump] region length exceeds", length)
        assert "=== RAMDUMP 0x" not in log
    print("Native RAM region lengths and capture filenames passed")


def check_dumps(root):
    dump = root / "ram"
    parts = [root / name for name in ("ram", "ram.regs", "ram.memlog", "ram.calllog")]
    options = dict(DSP54_COSIM="1", DSP54_EXEC="inline", RAMDUMP=str(dump),
                   RAMDUMPAT="3000", RAMDUMPSTOP="1", MEMLOG="1", CALLLOG="1")
    for path in parts:
        path.write_bytes(b"previous")
    # Limit the child only. Turn SIGXFSZ into a short write the runner can handle.
    limited = ["bash", "-c", 'trap "" XFSZ; ulimit -f 1024; exec "$@"', "_", *COMMAND]
    log = replay(root, "short", limited, expected=2, **options)
    require(log, "[ramdump] cannot", "short")
    assert "RAMDUMP done" not in log and "[ramdump] wrote" not in log
    assert all(p.read_bytes() == b"previous" for p in parts)
    assert not list(root.glob(".dct3-save-*"))

    parts[-1].unlink()
    parts[-1].mkdir()
    log = replay(root, "blocked", COMMAND, expected=2, **options)
    require(log, f"[ramdump] cannot stage {parts[-1]}", "blocked")
    assert all(p.read_bytes() == b"previous" for p in parts[:-1])
    assert not list(root.glob(".dct3-save-*"))
    parts[-1].rmdir()

    for knob in ("MEMLOGN", "CALLLOGN"):
        log = replay(root, knob, COMMAND, expected=2, **options, **{knob: str(2**63 - 1)})
        require(log, "cannot allocate " + knob[:-1], knob)

    # At the first poll a stopping dump wins over pending probe messages.
    log = replay(root, "first", COMMAND, SENDLOG="1", SENDLOG_PC="bad",
                 **dict(options, RAMDUMPAT="0"))
    require(log, "=== stopped: RAMDUMP done ===", "first")
    assert "invalid SENDLOG" not in log
    dump.unlink()
    log = replay(root, "capture", COMMAND, **options)
    require(log, "=== stopped: RAMDUMP done ===", "capture")
    assert dump.stat().st_size == 16 * 1024 * 1024
    assert parts[1].read_text().startswith("# ramdump regs @ step 3000 ")
    full = [p.read_text().splitlines()[1:] for p in parts[2:]]
    assert all(records for records in full)
    # Compare the last records after wrapping with the full-length dump.
    for size in (1, 3):
        replay(root, f"wrap-{size}", COMMAND, MEMLOGN=str(size), CALLLOGN=str(size),
               **options)
        for path, records in zip(parts[2:], full):
            assert path.read_text().splitlines()[1:] == records[-size:]
    for p in parts:
        p.unlink()
    log = replay(root, "fallback", COMMAND, expected=7, TEST_NATIVE_STOP="exit", **options)
    require(log, "[ramdump] fault-exit fallback: step=3000 ", "fallback")
    assert dump.stat().st_size == 16 * 1024 * 1024 and all(p.exists() for p in parts)
    assert not list(root.glob(".dct3-save-*"))
    print("Native capture, failed writes and fault-exit fallback passed")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="native-stops-", dir=os.environ["TMPDIR"]) as work:
        check(Path(work))
        check_checkpoint(Path(work))
        check_replay_lcd(Path(work))
        check_string_probe(Path(work))
        check_overrides(Path(work))
        check_scenario_admission(Path(work))
        check_call_options(Path(work))
        check_ram_writer(Path(work))
        check_pc_probes(Path(work))
        check_scenario_restart(Path(work))
        check_snapshot_errors(Path(work))
        check_trace_window(Path(work))
        check_io_probes(Path(work))
        check_regions(Path(work))
        check_dumps(Path(work))
