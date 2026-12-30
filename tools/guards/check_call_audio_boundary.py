#!/usr/bin/env python3
"""Check 5110 keypad wiring, HLE paging hooks and bounded call logging.

The native C54x call and earpiece replays exercise the separate radio path.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]


def read(relative: str) -> str:
    path = ROOT / relative
    try:
        return path.read_text(encoding="utf-8", errors="replace")
    except OSError as exc:
        raise RuntimeError(f"cannot read {path}: {exc}") from exc


def function_body(source: str, marker: str) -> str:
    start = source.find(marker)
    if start < 0:
        raise RuntimeError(f"missing function marker {marker!r}")
    brace = source.find("{", start)
    if brace < 0:
        raise RuntimeError(f"missing opening brace for {marker!r}")
    depth = 0
    for index in range(brace, len(source)):
        if source[index] == "{":
            depth += 1
        elif source[index] == "}":
            depth -= 1
            if depth == 0:
                return source[start : index + 1]
    raise RuntimeError(f"unterminated function {marker!r}")


def main() -> int:
    try:
        keylines = read("src/models/keylines_5110.h")
        profile = read("src/models/5110/profile.c")
        rom4 = read("src/dsp/hle/rom4.c")
        adapter = read("src/dsp/hle/hle_compat.c")
        page_entry = function_body(adapter, "int rom4_queue_incoming_page(")
        page_engine = function_body(rom4, "int rom4_queue_page(")
        target = function_body(adapter, "static Rom6Dsp *rom6_incoming_target(")
        services = {
            name: function_body(adapter, f"int rom6_queue_incoming_{name}(")
            for name in ("call", "sms", "sms_bin")
        }
        boot_trace = read("tools/boot_trace_loop.c")
        execute = function_body(boot_trace, "BootTracePhase boot_trace_execute(")
        advance = function_body(boot_trace, "BootTraceStep boot_trace_advance(")
        frontend = read("tools/boot_trace_frontend.c")
        calls = read("tools/boot_trace_calls.c")
        sources = [read(str(path.relative_to(ROOT)))
                   for path in sorted((ROOT / "tools").glob("boot_trace*.[ch]"))]
        poll = function_body(frontend, "BootTraceStep boot_trace_poll_frontend(")
        commands = function_body(frontend, "static void boot_trace_host_commands(")
    except RuntimeError as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 2

    errors: list[str] = []

    # The physical NSE-1 matrix is the Family-B layout.  SEND/END are not
    # merely absent from the replay vocabulary: no such key line exists in
    # the model profile, so a synthetic "send" event would not be hardware
    # input for a 5110.
    if re.search(r"\bKK_SEND\b", keylines):
        errors.append("keypad: 5110 matrix unexpectedly contains KK_SEND")
    if re.search(r"\bKK_END\b", keylines):
        errors.append("keypad: 5110 matrix unexpectedly contains KK_END")
    for token in ("KK_1", "KK_0", "KK_SOFT1", "KK_SOFT2", "KK_PWR"):
        if not re.search(rf"\b{token}\b", keylines):
            errors.append(f"keypad: missing expected matrix token {token}")

    if ".dsp = &mad2_dsp_c54x" not in profile:
        errors.append("profile: native 5110 is no longer bound to mad2_dsp_c54x")

    # The ROM4 HLE service exposes the bounded paging fixture.
    if re.search(r"rom4_queue_incoming_(?:call|sms)", rom4 + adapter):
        errors.append("rom4: unexpected incoming-call/SMS queue API")
    if "dsp != &mad2_dsp_rom4" not in page_entry:
        errors.append("rom4: page API lost its ROM-4 engine guard")
    if "rom4_queue_page(" not in page_entry or "rom4_rp_defer(" not in page_engine:
        errors.append("rom4: missing deferred page route")
    if any(token in page_entry + page_engine for token in ("mdi_d2m_append", "rom4_enqueue", "m->mem[")):
        errors.append("rom4: page API bypasses the paced radio scheduler")
    for name in ("rom4_queue_incoming_call", "rom4_queue_incoming_sms"):
        if any(name in src for src in sources):
            errors.append(f"boot_trace: unexpected ROM-4 incoming-service call {name}")
    page_calls = sum(len(re.findall(r"\brom4_queue_incoming_page\s*\(", source))
                     for source in sources)
    if page_calls != 1:
        errors.append(f"boot_trace: expected one page route, found {page_calls}")
    page_route = re.search(
        r"if\s*\(\s*cmd->page_pending\s*&&\s*!run->gsm_live_peer_enabled\s*&&\s*"
        r"mad2->rtc_mono\s*>=\s*cmd->page_cycle\s*\)\s*\{\s*"
        r"bool\s+queued\s*=\s*cmd->page_nonempty\s*&&\s*rom4_queue_incoming_page\s*\(",
        commands,
    )
    if (page_route is None or "boot_trace_host_commands(run, host)" not in poll or
            "boot_trace_poll_frontend(run, &loop->host)" not in advance or
            "boot_trace_advance(&loop, run, pc)" not in execute):
        errors.append("boot_trace: missing guarded ROM-4 incoming-page route")

    # Normal P1 output is a transition log, not a ledger-event trace.  Active
    # speech advances the immutable evidence ledger continuously; tying printf
    # to accepted events or sequence movement puts host I/O in AUDIO_LOOP and
    # can materially slow the interpreter.  Detailed event output remains the
    # job of the explicit, bounded GSM_CALL_P1_TRACE observer.
    transition_log = re.search(
        r"if\s*\((?P<gate>[^{}]*?)\)\s*\{\s*"
        r'provenance_out\("\[gsm-call\] transition ',
        calls,
        re.DOTALL,
    )
    if transition_log is None:
        errors.append("boot_trace: missing transition-only P1 call log")
    else:
        gate = transition_log.group("gate")
        for token in ("run->gsm_p1.call.stage != run->mt_call.last_stage",
                      "run->gsm_p1.call.reason != run->mt_call.last_reason"):
            if token not in gate:
                errors.append(f"boot_trace: transition log gate missing {token}")
        for token in ("accepted", "last_sequence", "seq_before"):
            if token in gate:
                errors.append(f"boot_trace: P1 event churn still drives printf via {token}")

    if "dsp != &mad2_dsp_rom6" not in target:
        errors.append("rom6: incoming service selector lost its ROM-6 engine guard")
    for label, body in services.items():
        if "rom6_incoming_target(m, dsp, imsi)" not in body or "if (!r) return 0;" not in body:
            errors.append(f"rom6: incoming {label} API bypasses engine selection")

    if errors:
        print("FAIL 5110 call-audio boundary")
        for error in errors:
            print(f"- {error}")
        return 1

    print("PASS 5110 call-audio boundary")
    print("keypad=family-B,no-send-end-line")
    print("native=profile-5110->mad2_dsp_c54x")
    print("hle-incoming-service=rom4-page-only,rom6-call-sms")
    print("invariants=static-only,paged-through-pch,no-rf-replay,no-mailbox-injection,transition-only-call-log")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
