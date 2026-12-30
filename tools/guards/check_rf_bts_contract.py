#!/usr/bin/env python3
"""Check the native 5110 independent-BTS RF contract.

This is deliberately static and cheap.  It verifies that the RF source has a
single acquisition lock, that receive arms cannot retime a locked air clock,
that BCCH payload selection follows absolute air FN, and that common-control
frames have a deterministic filler waveform.  It does not claim that the
firmware has camped; the dynamic native-camp checker owns that assertion.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
SOURCE_PATH = ROOT / "src/hw/cobba/cobba.c"
HEADER_PATH = ROOT / "src/mad2/cobba.h"
PORT_TRACE_PATH = ROOT / "src/harness/diagnostics/dsp54_port_trace.c"
BRIDGE_DIR = ROOT / "src/dsp/c54x"
EDGE_CONTRACT_PATH = ROOT / "src/dsp/c54x/dsp54_rf_edge_contract.h"


def function_body(source: str, marker: str) -> str:
    # Phase 9.8y: cross-file transitional linkage leaves forward
    # declarations ahead of definitions; skip decl-only hits (a `;`
    # before the opening `{`) so markers resolve to the definition.
    search_from = 0
    while True:
        start = source.find(marker, search_from)
        if start < 0:
            raise RuntimeError(f"missing function marker {marker!r}")
        brace = source.find("{", start)
        if brace < 0:
            raise RuntimeError(f"missing opening brace for {marker!r}")
        semi = source.find(";", start, brace)
        if semi < 0:
            break
        search_from = semi + 1
    depth = 0
    in_string = False
    escaped = False
    for index in range(brace, len(source)):
        char = source[index]
        if in_string:
            if escaped:
                escaped = False
            elif char == "\\":
                escaped = True
            elif char == '"':
                in_string = False
            continue
        if char == '"':
            in_string = True
        elif char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                return source[start : index + 1]
    raise RuntimeError(f"unterminated function {marker!r}")


def main() -> int:
    try:
        source = SOURCE_PATH.read_text(encoding="utf-8", errors="replace")
        # Phase 9.8 physical split: ownership clusters moved to cobba_*.c
        # siblings.  Shape assertions span the whole RF source set, with
        # cobba.c first so function markers keep resolving to the hub.
        import glob as _cglob
        for _sib in sorted(
            _cglob.glob(str(ROOT / "src/mad2/cobba_*.c"))
            + _cglob.glob(str(ROOT / "src/hw/cobba/cobba_*.c"))
            + _cglob.glob(str(ROOT / "src/gsm/radio/gsm_radio_*.c"))
            + _cglob.glob(str(ROOT / "src/gsm/bts/gsm_bts_*.c"))
            + _cglob.glob(str(ROOT / "src/harness/diagnostics/contract.c"))
        ):
            if Path(_sib) != SOURCE_PATH:
                source += open(_sib, encoding="utf-8", errors="replace").read()
        # State-shape assertions consult the owned CobbaRfState definition,
        # which lives in the header since Phase 6 (function bodies stay in
        # the .c, which `source` still covers alone).
        state = HEADER_PATH.read_text(encoding="utf-8", errors="replace")
        state += (ROOT / "src/gsm/radio/radio.h").read_text(
            encoding="utf-8", errors="replace")
        state += source
        edge_contract = EDGE_CONTRACT_PATH.read_text(
            encoding="utf-8", errors="replace")
        port_trace = PORT_TRACE_PATH.read_text(encoding="utf-8")
        bridge = "\n".join(path.read_text(encoding="utf-8")
                           for path in sorted(BRIDGE_DIR.glob("*.c")))
        definitions = bridge + "\n".join(path.read_text(encoding="utf-8")
                                         for path in sorted(BRIDGE_DIR.glob("*.h")))
    except OSError as exc:
        print(f"FAIL: cannot read {SOURCE_PATH}: {exc}", file=sys.stderr)
        return 2

    errors: list[str] = []
    try:
        lazy = function_body(source, "void rf_lazy(CobbaRfOwner *owner)")
        sync = function_body(source, "void cobba_rf_sync_advance")
        sch = function_body(source, "void cobba_rf_align_sch")
        xcch = function_body(source, "void cobba_rf_align_next_xcch")
        align = function_body(
            source,
            "static void cobba_rf_align_frame_at_lead(CobbaRfOwner *owner,",
        )
        settings = function_body(port_trace, "Dsp54PortLog dsp54_port_log_settings(")
        init = function_body(bridge, "static int c54x_init_ctx(")
        ledger = function_body(bridge, "static void rf_window_end_mode2(")
        sample = function_body(source, "uint16_t rf_generate_sample")
        incoherent = function_body(
            source, "int cobba_rf_receiver_incoherent"
        )
        advance = function_body(source, "void cobba_rf_advance")
        skip = function_body(source, "void cobba_rf_skip")
        clock = function_body(source, "void cobba_rf_clock_block")
        clock_at = function_body(source, "void cobba_rf_clock_block_at(")
        capture_entry = function_body(
            source, "CobbaRfLatchResult cobba_rf_latch_frame_capture("
        )
        capture_with_observer = function_body(
            source, "CobbaRfLatchResult cobba_rf_latch_frame_capture_with_observer("
        )
        capture = function_body(source, "static CobbaRfLatchResult rf_latch_frame_capture(")
        activate_offset = function_body(
            source, "int cobba_rf_activate_latched_capture_offset"
        )
        contract_copy = function_body(source, "static void rf_contract_state_copy")
        service = function_body(bridge, "uint64_t ctsi_rx_block_service(")
        contract = function_body(source, "void cobba_rf_contract_state")
        contract_peek = function_body(
            source, "void cobba_rf_contract_peek_state"
        )
    except RuntimeError as exc:
        print(f"FAIL 5110 native RF BTS contract\n- {exc}")
        return 1

    if 'getenv("DSP54_RF_BTS")' not in lazy:
        errors.append("rf_lazy: DSP54_RF_BTS is not parsed once at initialization")
    if 'getenv("DSP54_COSIM")' not in lazy or "radio->on && cosim != NULL" not in lazy:
        errors.append("native co-sim does not default RF and immutable BTS on")
    if "int      bts_on, bts_locked" not in state:
        errors.append("RF state has no independent timeline/one-time lock fields")
    if "int synth_discriminator" not in state:
        errors.append("RF state has no opt-in synth/BTS frequency discriminator")
    if 'getenv("DSP54_RF_SYNTHDISC")' not in lazy:
        errors.append("rf_lazy: DSP54_RF_SYNTHDISC is not parsed once at initialization")
    if "int continuous_carrier" not in state:
        errors.append("RF state has no opt-in continuous configured-carrier discriminator")
    if 'getenv("DSP54_RF_CONTINUOUS")' not in lazy:
        errors.append("rf_lazy: DSP54_RF_CONTINUOUS is not parsed once at initialization")
    if "GsmBtsState bts" not in state:
        errors.append("RF state has no frozen network-owned BTS configuration")
    if "cobba_rf_install_bts_config" not in source:
        errors.append("BTS configuration has no explicit install edge")
    if "cobba_rf_set_plmn" in source or "cobba_rf_set_plmn" in bridge:
        errors.append("port-0x27/read path can still mutate the BTS PLMN")
    if not re.search(r"if\s*\(\s*(?:st->bts_on|\*bts_on|rf->bts_on)\s*\)\s*return", sync):
        errors.append("sync_advance can still move the independent BTS timeline")
    if not re.search(r"if\s*\(\s*(?:st->bts_on|\*bts_on)\s*\)\s*\{", sch):
        errors.append("SCH arm has no independent-BTS branch")
    if "if (!*bts_locked)" not in sch or "*bts_locked = 1" not in sch:
        errors.append("SCH acquisition does not record exactly one mapping lock")
    if not re.search(r"if\s*\(\s*(?:st->bts_on|\*bts_on)\s*\)\s*\{", xcch):
        errors.append("xCCH arm has no independent-air observation branch")
    bts_start = xcch.find("if (*bts_on")
    bts_end = xcch.find("return;", bts_start)
    bts_xcch = xcch[bts_start:bts_end] if bts_start >= 0 and bts_end >= 0 else ""
    if "cobba_rf_align_frame(" in bts_xcch:
        errors.append("locked xCCH branch still calls a retiming helper")
    if not re.search(r"if\s*\(\s*(?:st->bts_on|\*bts_on)\s*\)\s*\{", align):
        errors.append("frame alignment helper lacks independent-air no-retime guard")
    if not re.search(
        r"uint32_t logical_fn\s*=\s*\(\*bts_on\s*&&\s*\*bts_locked\)\s*\?\s*radio->fn",
        sample,
    ):
        errors.append("BCCH payload selection is not tied to absolute air FN in BTS mode")
    if "void rf_bts_ccch_init" not in source or "gsm_ts0_sched" not in source:
        errors.append("missing deterministic BTS common-control filler")
    if ("0x15, 0x06, 0x21, 0x00, 0x01, fill" not in source or
            "st->observer.ccch_fillbyte = 0xF0u;" not in source or
            "st->observer.ccch_fillfsbyte = 0xF0u;" not in source):
        errors.append("CCCH/PCH filler is not the valid no-identity Paging Fill")
    if "g_bts_ccch_block_starts[9]" not in source:
        errors.append("CCCH/PCH filler has no nine-block absolute-T3 schedule")
    if "(g_rf.fn / 51u) & 3u" in sample or "(st->fn / 51u) & 3u" in sample:
        errors.append("CCCH/PCH burst index still derives from multiframe number")
    if not re.search(
        r"\*bts_on\s*&&\s*(?:\*bts_locked\s*&&\s*)?bt\s*==\s*'C'",
        sample,
    ) or "rf_bts_ccch_burst(radio->fn, &burst)" not in sample:
        errors.append("CCCH/PCH filler is not emitted on scheduled C frames")
    if ("handset->synth_discriminator" not in incoherent or
            "bts->frozen" not in incoherent or
            "handset->synth_arfcn != bts->cfg.arfcn" not in incoherent):
        errors.append("sample path lacks the frozen-BTS versus synth-channel discriminator")
    if not re.search(
        r"int incoherent_offchannel\s*=\s*!rx_on_cell_fallback\s*&&\s*!on_scan_cell\s*&&\s*"
        r"\(\s*tune_arfcn\s*==\s*COBBA_RF_ARFCN_UNTUNED\s*\|\|\s*"
        r"cobba_rf_receiver_incoherent\(handset,\s*bts\)\s*\)\s*;",
        sample,
    ):
        errors.append("sample path lost the untuned or incoherent receiver gate")
    if "COBBA_RF_ARFCN_UNTUNED" not in incoherent:
        errors.append("incoherence helper does not recognize explicit untuned state")
    if ("incoherent_offchannel" not in sample or
            "direct = 0" not in sample or "step = -1" not in sample or
            "rf_noise_sample(" not in sample):
        errors.append("off-channel discriminator does not force deterministic incoherent noise")
    if ("static void rf_bts_dummy_init" not in source or
            "gsm_normal_burst(coded[b]" not in source or
            "rf_gmsk_laurent_2sps(radio, handset, bits, radio->dummy_wave[b])" not in source):
        errors.append("continuous-carrier filler is not built from normal bursts and Laurent GMSK")
    if ("int rf_bts_continuous_sample" not in source or
            "RF_SLOT_QS" not in source or "RF_NORMAL_BURST_QS" not in source or
            "handset->continuous_carrier" not in sample or
            "arfcn == bts->cfg.arfcn" not in sample):
        errors.append("continuous-carrier path is not restricted to the frozen configured ARFCN")
    if "*bts_on && bts->frozen" not in sample:
        errors.append("continuous-carrier path is not restricted to the independent BTS timeline")
    if "rf_refresh_air_cursor(" not in advance or "rf_refresh_air_cursor(" not in skip:
        errors.append("air cursor is not refreshed at receiver/timer boundaries")
    if "cobba_rf_master_cycle" not in source or "/ 12u" not in source:
        errors.append("BTS clock is not derived from the 13 MHz quarter-symbol cadence")
    if "bts_phase_qs" not in source or "bts_emit_qs" not in source:
        errors.append("BTS phase and emission cursor are not represented independently")
    if (not re.search(
            r"cobba_rf_clock_block_at\(\s*o\s*,\s*cell_arfcn\s*,\s*words\s*,"
            r"\s*o->state->bts\.clock\.qs\s*\)", clock
            ) or not re.search(
            r"cursor_master\s*=\s*end_qs\s*<\s*rf->bts\.clock\.qs\s*"
            r"\?\s*end_qs\s*:\s*rf->bts\.clock\.qs\s*;", clock_at
            ) or not re.search(
            r"cursor_start\s*=\s*cursor_master\s*>\s*\(uint64_t\)words\s*"
            r"\?\s*cursor_master\s*-\s*\(uint64_t\)words\s*:\s*0u\s*;",
            clock_at,
            )):
        errors.append("FIFO blocks are not positioned from the monotonic master-cycle window")
    if not re.search(r"if\s*\((?:st->bts_on|\*bts_on|rf->bts_on)\)\s*\{[\s\S]*?return;", advance):
        errors.append("timer expiry can still reconcile elapsed time into BTS phase")
    if not re.search(r"if\s*\((?:st->bts_on|\*bts_on|rf->bts_on)\)\s*\{[\s\S]*?return;", skip):
        errors.append("receiver-off skip can still advance BTS phase")
    if ("rf_contract_state_copy(" not in contract or
            "rf_contract_state_copy(" not in contract_peek):
        errors.append("RF contract snapshots do not share the complete copy helper")
    if ("out->master_cycle" not in contract_copy or
            "out->emitted_qs" not in contract_copy):
        errors.append("contract snapshot omits master/emission clock state")
    if ("out->bts_timeline" not in contract_copy or
            "out->bts_locked" not in contract_copy):
        errors.append("contract snapshot omits BTS timeline/lock state")
    if "handset->fifo_clocked = 0" not in lazy:
        errors.append("RF FIFO is marked clocked before the first receive block")
    if ("return cobba_rf_latch_frame_capture_with_observer(" not in capture_entry or
            "return rf_latch_frame_capture(owner, channel, geometry, observer, 0)"
            not in capture_with_observer):
        errors.append("COBBA P04 capture does not use the completed-slot capture path")
    if ("geometry.ordinary_lead_qs" not in capture or
            "geometry.assigned_lead_qs" not in capture or
            "rf_capture_first_air_qs(frame_air_qs, lead_qs" not in capture):
        errors.append("COBBA slot-0 capture does not use typed lead geometry")
    lead_expr = (
        r"topology\s*==\s*DSP54_RF_TOPOLOGY_PLUSSA_CRFU\s*\?\s*8u\s*:\s*64u"
    )
    if ("GsmRadioCaptureGeometry" not in edge_contract or
            len(re.findall(lead_expr, edge_contract)) < 2):
        errors.append("typed RF topology contract does not retain the two-symbol lead")
    if ("RF_NORMAL_BURST_END_QS" not in capture or
            not re.search(r"frame_pos\s*<\s*RF_NORMAL_BURST_END_QS[\s\S]*?--frame", capture)):
        errors.append("COBBA p04 latch does not retain the latest completed TS0 frame")
    if ("*bts_emit_qs = saved_emit" not in capture and
            "rf->bts_emit_qs = saved_emit" not in capture):
        errors.append("COBBA historical capture does not restore the live BTS cursor")
    if ("radio->capture_valid = 0" not in activate_offset and
            "rf->radio.capture_valid = 0" not in activate_offset):
        errors.append("COBBA retained capture can be replayed more than once")
    if ("pa == 0x04" not in bridge or
            "cobba_rf_latch_frame_capture" not in bridge or
            "cobba_rf_activate_latched_capture_offset" not in bridge):
        errors.append("DSP bridge does not join RF-control capture to mode-2 readout")
    latch_site = bridge.find("cobba_rf_latch_frame_capture")
    if latch_site >= 0 and "0x1836" in bridge[max(0, latch_site - 300):latch_site]:
        errors.append("COBBA p04 capture is still gated by DSP descriptor RAM")
    promoted_knobs = (
        "DSP54_CTSI_LOCAL_REBASE",
        "DSP54_CTSI_0F_PHASEBANK\"",
        "DSP54_CTSI_0F_NEGATIVE_PRELOAD",
        "DSP54_CTSI_COUNTER_BLOCK",
        "DSP54_CTSI_COUNTER_FRAME_ANCHOR",
        "DSP54_CTSI_COUNTER_SHADOW_RELOAD",
        "DSP54_CTSI_COUNTER_SHADOW_EDGES",
        "DSP54_CTSI_RX_BLOCK_CLOCK",
        "DSP54_CTSI_RX_BLOCK_BCCH",
        "DSP54_CTSI_RX_BLOCK_SUPPRESS_FRAME_INT0",
        "DSP54_CTSI_RX_BLOCK_RETAIN_PHASE",
        "DSP54_CTSI_RX_BLOCK_ASYNC",
        "DSP54_CTSI_RX_BLOCK_MEASURE",
        "DSP54_CTSI_RX_BLOCK_ACQ",
        "DSP54_CTSI_OP02_UPCOMING_GENERATION",
    )
    for knob in promoted_knobs:
        if knob in definitions:
            errors.append(f"promoted native timing contract still exposes knob {knob}")
    # The former one-way feature switches are now hardware behavior.
    # A hardwired true shadow is as unnecessary as a selectable one.
    retired = (
        "ctsi_port0f_phasebank", "ctsi_port0f_negative_preload",
        "ctsi_counter_block", "ctsi_counter_shadow_reload",
        "ctsi_rx_block_clock", "ctsi_rx_block_suppress_frame_int0",
        "ctsi_rx_block_retain_phase",
        "ctsi_rx_block_async", "ctsi_rx_block_measure", "ctsi_rx_block_acq",
        "rf_block_retained_next", "rf_block_retained_valid",
        "rf_block_retune_seeded", "rf_early_common_slot",
    )
    for name in retired:
        if re.search(rf"\b{name}\b", definitions):
            errors.append(f"duplicate CTSI timing state: {name}")
    # Sample P03 on each side of a grant. Only the shared service can
    # advance the producer. Runtime tests exercise INT0 after a clear.
    for boundary in ("ASYNC", "TICK"):
        call = rf"ctsi_rx_block_service\s*\([^;]*?DSP54_RF_BLOCK_SERVICE_{boundary}\s*\)"
        if len(re.findall(call, bridge)) != 1:
            errors.append(f"expected one P03 service at {boundary} boundary")
    advance_call = r"\bdsp54_bridge_rf_block_deadline_advance_due\s*\("
    if (len(re.findall(advance_call, service)) != 1 or
            len(re.findall(advance_call, bridge)) != 2):  # definition and sole call
        errors.append("P03 producer no longer has one deadline owner")
    if "dsp54_rf_rx_block_active(&gates)" not in bridge:
        errors.append("P03 producer no longer uses the observed hardware gate")
    if ("radio->acquisition.detector_now_block = now_block" not in source and
            "rf->radio.acquisition.detector_now_block = now_block" not in source):
        errors.append("FCCH detector block result is still discarded")
    if "void cobba_rf_reset_acquisition" not in source:
        errors.append("acquisition lifecycle reset is missing")
    if ("cobba_rf_next_sch_capture_qs" in bridge or
            "cobba_rf_fcch_relative_sch_capture_qs" in bridge or
            "cobba_rf_ctsi_oracle_enabled" in bridge):
        errors.append("bridge behavior still reaches a host RF/SCH timing oracle")
    # Parse once in the harness and use the policy of this bridge instance.
    if ('.rf_windowtrace = nonzero(getenv("DSP54_RF_WINDOWTRACE"))' not in settings
            or "DSP54_RF_WINDOWTRACE" in definitions):
        errors.append("RF window trace setting must be owned by the host port policy")
    if ("c->trace.policy.ports = dsp54_port_log_settings();" not in init
            or "#define g_rf_windowtrace (g_bc->trace.policy.ports.rf_windowtrace)" not in definitions):
        errors.append("bridge does not bind the RF window trace policy")
    if not re.search(r'if\s*\(g_rf_windowtrace\)\s*fprintf\(stderr,\s*"\[rf\] WINDOW-MODE2 ', ledger):
        errors.append("port-3-scoped transport ledger is missing or unguarded")
    if ("rf_window_mode2_valid" not in bridge or "mode2_valid_words" not in ledger
            or "expected_words=736" not in ledger):
        errors.append("transport ledger does not isolate the 23x32 semantic mode-2 window")
    if "cobba_rf_set_rx_enabled" not in bridge or "rf_window_note_read" not in bridge:
        errors.append("receiver-enable/read provenance is not bridged")
    # Handset firmware communicates over HPI. Only the radio and its
    # decoded uplink have authority over native channel transitions.
    for name in ("cobba_rf_reset_acquisition", "cobba_rf_native_channel_configure",
                 "rf_sdcch_uplink_received"):
        if re.search(rf"\b{name}\s*\(", bridge):
            errors.append(f"native DSP bridge calls radio control {name}")

    # Environment parsing is confined to rf_lazy; the sample path must remain
    # integer-only once the run has started.
    for match in re.finditer(r'getenv\("', source):
        if match.start() >= source.find("void rf_lazy(CobbaRfOwner *owner)") and match.start() < source.find("}\n\nint cobba_rf_enabled"):
            continue
        # The source has no other RF lazy helper.  Keep this conservative so a
        # future knob cannot accidentally land in rf_generate_sample().
        line = source.count("\n", 0, match.start()) + 1
        if match.start() >= source.find("uint16_t rf_generate_sample") and match.start() < source.find("void cobba_rf_clock_block"):
            errors.append(f"rf_generate_sample path contains getenv at line {line}")

    if errors:
        print("FAIL 5110 native RF BTS contract")
        for error in errors:
            print(f"- {error}")
        return 1

    print("PASS 5110 native RF BTS contract")
    print("mode=cosim-default-immutable-BTS,acquisition=mapping-lock-record-only,arms=observe-only")
    print("air=absolute-fn-51multiframe,bcch=air-fn-selected,ccch=deterministic-fill")
    print("invariants=no-locked-retime,no-request-fn-rewrite,clock-refresh-on-off-air")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
