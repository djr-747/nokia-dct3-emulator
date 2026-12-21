#!/usr/bin/env python3
"""Enforce the 5110 C54x/bridge private-state boundary.

Bridge behavior must not call the raw PC/register/private-DARAM inspection
APIs, and the C54x core must not call COBBA directly. Diagnostic code uses the
named dsp54_diag_* seams instead. Private observations redact or return zero
unless DSP54_PRIVATE_OBS=1 explicitly unlocks them. Private poke experiments
separately require DSP54_PRIVATE_MUTATION=1. Host/BTS observations have their
own lock. Canonical audits prove that none of the three authorities was
reached.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

try:
    from .private_observation_contract import (
        bridge_state_errors, cpu_boundary_errors, function_body, observation_errors,
    )
except ImportError:
    from private_observation_contract import (
        bridge_state_errors, cpu_boundary_errors, function_body, observation_errors,
    )


ROOT = Path(__file__).resolve().parents[2]
CPU = ROOT / "src/lib/c54"
DSP_C54X = ROOT / "src/dsp/c54x"


BEHAVIOR_PATHS = tuple(
    path
    for pattern in ("dsp54_bridge_*.c", "dsp54_bridge_*.h")
    for path in sorted(DSP_C54X.glob(pattern))
    if path.name not in ("dsp54_bridge_diag.c", "dsp54_bridge_diag.h",
                         "dsp54_bridge_port_trace.c")
) + (DSP_C54X / "mad2_dsp_c54x.c",)
# The port-trace TU owns extracted observation wrappers.  Keep raw COBBA
# access confined to these exact wrapper bodies; the rest remains forbidden.
RF_OBSERVATION_SEAMS = {
    "cobba_rf_contract_peek_state": ("void dsp54_diag_rf_contract_state",),
    "cobba_rf_last_frame": ("uint32_t dsp54_diag_rf_last_frame",),
    "cobba_rf_last_pos": ("uint32_t dsp54_diag_rf_last_pos",),
    "cobba_rf_last_burst": ("char dsp54_diag_rf_last_burst",),
    "cobba_rf_time": ("uint32_t dsp54_diag_rf_time",),
    "cobba_rf_bts_timeline": ("int dsp54_diag_rf_bts_timeline",),
    "cobba_rf_fifo_count": ("unsigned dsp54_diag_rf_fifo_count",),
    "cobba_rf_fifo_dropped": ("uint32_t dsp54_diag_rf_fifo_dropped",),
    "cobba_rf_fifo_underruns": ("uint32_t dsp54_diag_rf_fifo_underruns",),
    "cobba_rf_transport_last_seq": ("uint32_t dsp54_diag_rf_transport_last_seq",),
    "cobba_rf_fifo_prov_mode2_enabled": (
        "int dsp54_diag_rf_fifo_prov_mode2_enabled",
        "int dsp54_diag_rf_last_sample_provenance",
    ),
    "cobba_rf_fifo_prov_sch_enabled": ("int dsp54_diag_rf_fifo_prov_sch_enabled",),
    "cobba_rf_fifo_prov_xcch_enabled": ("int dsp54_diag_rf_fifo_prov_xcch_enabled",),
    "cobba_rf_fifo_prov_arm_mode2": (
        "void dsp54_diag_rf_fifo_prov_arm_mode2",
    ),
    "cobba_rf_last_sample_provenance": (
        "int dsp54_diag_rf_last_sample_provenance",
    ),
}
# Sanctioned modeled-hardware datapath (NOT private observation): these
# behavior functions touch live DARAM as the modeled silicon would — the
# measurement engine publishing done bits, the ROM4 synth selector adapter
# reading live divider state. Bare-COSIM registration depends on them running
# unconditionally, so the fail-closed dsp54_diag_* seams (zero unless
# DSP54_PRIVATE_OBS/MUTATION unlocks them) are semantically wrong here.
# Anchored per (file, function, primitive): anything else raw in these
# functions still fails, and a rename/removal of the function fails closed
# (the exemption stops applying).
SANCTIONED_DATAPATH = {
    # Keys are definition-anchored markers (return type included) so same-file
    # call sites can never misplace the span; function_body scans from the marker.
    "src/dsp/c54x/dsp54_bridge_cobba.c": {
        "void cobba_meas_engine_drain": ("dsp54_daram_set_bits",),
    },
    "src/dsp/c54x/dsp54_bridge_synth.c": {
        "static Dsp54RfSynthSelector synth_selector_read": ("dsp54_data_peek",),
    },
}
FORBIDDEN = (
    "dsp54_status",
    "dsp54_data_peek",
    "dsp54_daram_set_bits",
    "dsp54_diag_p39_local_observe",
    "dsp54_comm_pc",
    "dsp54_data_poke",
    "dsp54_api_poke",
    "dsp54_seed_daram_from_prog",
    "cobba_rf_contract_state",
    "cobba_rf_contract_peek_state",
    "cobba_rf_last_frame",
    "cobba_rf_last_pos",
    "cobba_rf_last_burst",
    "cobba_rf_time",
    "cobba_rf_bts_timeline",
    "cobba_rf_fifo_count",
    "cobba_rf_fifo_dropped",
    "cobba_rf_fifo_underruns",
    "cobba_rf_transport_last_seq",
    "cobba_rf_last_sample_provenance",
    "cobba_rf_fifo_prov_mode2_enabled",
    "cobba_rf_fifo_prov_sch_enabled",
    "cobba_rf_fifo_prov_xcch_enabled",
    "cobba_rf_fifo_prov_arm_mode2",
)


def sanctioned_ranges(source: str, relpath: str) -> list[tuple[int, int, str]]:
    """(start_line, end_line, primitive) spans exempted by SANCTIONED_DATAPATH.

    A missing/renamed function raises, so the exemption fails closed.
    """
    spans: list[tuple[int, int, str]] = []
    for func, primitives in SANCTIONED_DATAPATH.get(relpath, {}).items():
        body = function_body(source, func)
        start = source.count("\n", 0, source.find(body)) + 1
        end = start + body.count("\n")
        for primitive in primitives:
            spans.append((start, end, primitive))
    return spans


def main() -> int:
    errors: list[str] = []
    for path in BEHAVIOR_PATHS:
        try:
            source = path.read_text(encoding="utf-8", errors="replace")
        except OSError as exc:
            print(f"FAIL private-observation-boundary: {exc}", file=sys.stderr)
            return 2
        relpath = str(path.relative_to(ROOT))
        if path.name == "dsp54_bridge_cobba.c":
            try:
                p39 = function_body(source, "static void p39trace_emit(")
            except RuntimeError as exc:
                errors.append(str(exc))
            else:
                if not re.search(r"if \(!g_hot_env\.p39trace_on \|\| !g_hot_env\.p39trace_left "
                                 r"\|\| !g_dsp\)\s*return;\s*if \(!dsp54_diag_p39_local_observe\(",
                                 p39):
                    errors.append("P39 read requires the bounded trace to be enabled first")
        try:
            exempt = sanctioned_ranges(source, relpath)
        except RuntimeError as exc:
            errors.append(f"{relpath}: sanctioned-datapath shape unavailable: {exc}")
            exempt = []
        for primitive in FORBIDDEN:
            for match in re.finditer(rf"\b{re.escape(primitive)}\s*\(", source):
                line = source.count("\n", 0, match.start()) + 1
                if (primitive == "dsp54_diag_p39_local_observe" and
                        path.name == "dsp54_bridge_cobba.c" and
                        source.count(primitive) == 1):
                    continue
                if any(s <= line <= e and p == primitive
                       for s, e, p in exempt):
                    continue
                errors.append(f"{path.relative_to(ROOT)}:{line}: raw {primitive} call")
        for match in re.finditer(r"(?:->|\.)cur_io_pc\b", source):
            line = source.count("\n", 0, match.start()) + 1
            errors.append(f"{path.relative_to(ROOT)}:{line}: raw MCU PC observation")
        errors.extend(bridge_state_errors(source, relpath))

    if not (CPU / "run.c").is_file():
        errors.append("Missing C54 execution source")
    for path in CPU.rglob("*"):
        if path.suffix in (".h", ".c", ".inc"):
            errors.extend(cpu_boundary_errors(path.read_text(), path, CPU))

    diag = (DSP_C54X / "dsp54_bridge_diag.c").read_text(
        encoding="utf-8", errors="replace"
    )
    port_trace = (DSP_C54X / "dsp54_bridge_port_trace.c").read_text(
        encoding="utf-8", errors="replace"
    )
    sanctioned_rf_calls: dict[str, list[tuple[int, int]]] = {}
    for primitive, functions in RF_OBSERVATION_SEAMS.items():
        for marker in functions:
            try:
                body = function_body(port_trace, marker)
            except RuntimeError as exc:
                errors.append(f"dsp54_bridge_port_trace.c: RF seam unavailable: {exc}")
                continue
            start = port_trace.find(body)
            sanctioned_rf_calls.setdefault(primitive, []).append(
                (start, start + len(body))
            )
        if not sanctioned_rf_calls.get(primitive):
            errors.append(f"dsp54_bridge_port_trace.c: missing {primitive} observer seam")
    for primitive in FORBIDDEN:
        for match in re.finditer(rf"\b{re.escape(primitive)}\s*\(", port_trace):
            if not any(start <= match.start() < end
                       for start, end in sanctioned_rf_calls.get(primitive, ())):
                line = port_trace.count("\n", 0, match.start()) + 1
                errors.append(
                    f"dsp54_bridge_port_trace.c:{line}: raw {primitive} call outside observer seam"
                )
    lifecycle = (DSP_C54X / "dsp54_bridge_lifecycle.c").read_text(
        encoding="utf-8", errors="replace"
    )
    errors.extend(observation_errors(diag))
    errors.extend(bridge_state_errors(port_trace, "dsp54_bridge_port_trace.c"))
    for seam in (
        "dsp54_diag_status",
        "dsp54_diag_data_peek",
        "dsp54_diag_mcu_pc",
        "dsp54_diag_data_poke",
        "dsp54_diag_rf_contract_state",
        "dsp54_diag_rf_bts_timeline",
        "dsp54_diag_rf_fifo_count",
        "dsp54_diag_rf_fifo_dropped",
        "dsp54_diag_rf_fifo_underruns",
        "dsp54_diag_rf_transport_last_seq",
        "dsp54_diag_rf_fifo_prov_mode2_enabled",
        "dsp54_diag_rf_fifo_prov_sch_enabled",
        "dsp54_diag_rf_fifo_prov_xcch_enabled",
        "dsp54_diag_rf_fifo_prov_arm_mode2",
        "dsp54_diag_rf_last_sample_provenance",
    ):
        if not re.search(rf"\b{seam}\s*\(", diag + port_trace):
            errors.append(f"dsp54 bridge diagnostic modules: missing {seam} seam")
    try:
        rf_wrapper = function_body(
            port_trace, "void dsp54_diag_rf_contract_state"
        )
    except RuntimeError as exc:
        errors.append(f"dsp54_bridge_port_trace.c: {exc}")
    else:
        if "cobba_rf_contract_peek_state(" not in rf_wrapper:
            errors.append(
                "dsp54_bridge_port_trace.c: RF contract seam must use the side-effect-free peek"
            )
        if "cobba_rf_contract_state(" in rf_wrapper:
            errors.append(
                "dsp54_bridge_port_trace.c: RF contract seam still reaches mutating snapshot"
            )
    try:
        rf_peek = function_body(
            (ROOT / "src/harness/diagnostics/contract.c").read_text(
                encoding="utf-8", errors="replace"
            ),
            "void cobba_rf_contract_peek_state",
        )
    except (OSError, RuntimeError) as exc:
        errors.append(f"contract.c: RF contract peek shape unavailable: {exc}")
    else:
        for forbidden in ("rf_lazy(", "rf_refresh_air_cursor(",
                          "cobba_rf_master_cycle(", "cobba_rf_advance("):
            if forbidden in rf_peek:
                errors.append(
                    f"cobba.c: RF contract peek must not call {forbidden[:-1]}"
                )
        if "if (!radio->init)" not in rf_peek and "if (!rf->radio.init)" not in rf_peek:
            errors.append("cobba.c: RF contract peek lacks uninitialized fail-closed guard")
        # Phase 9.10a: schedule derivation lives in the source-fill
        # helper; the peek seam must reach it and nothing else may
        # refresh state on that path.
        try:
            rf_fill = function_body(
                (ROOT / "src/harness/diagnostics/contract.c").read_text(
                    encoding="utf-8", errors="replace"
                ),
                "static void rf_contract_source_fill",
            )
        except (OSError, RuntimeError) as exc:
            errors.append(f"contract.c: RF contract source fill unavailable: {exc}")
        else:
            for forbidden in ("rf_lazy(", "rf_refresh_air_cursor(",
                              "cobba_rf_master_cycle(", "cobba_rf_advance("):
                if forbidden in rf_fill:
                    errors.append(
                        f"cobba.c: RF contract source fill must not call {forbidden[:-1]}"
                    )
            if "bts->clock.qs + (uint64_t)bts_phase_qs" not in rf_fill:
                errors.append("cobba.c: RF contract fill does not derive BTS schedule locally")
            if "(uint64_t)radio->nreads + radio->sync_advance" not in rf_fill:
                errors.append("cobba.c: RF contract fill does not derive legacy schedule locally")
            if "rf_contract_source_fill(" not in rf_peek:
                errors.append("cobba.c: RF contract peek does not fill from the narrow source port")
    for required in (
        'getenv("DSP54_PRIVATE_OBS")',
        'getenv("DSP54_PRIVATE_MUTATION")',
        'getenv("DSP54_HOST_OBS")',
        "if (!g_private_obs_policy.unlocked)",
        "if (!g_private_mutation_unlocked)",
        "if (!g_host_obs_unlocked)",
        "memset(out, 0, sizeof *out);",
        "return 0u;",
    ):
        if required not in diag:
            errors.append(f"dsp54_bridge_diag.c: fail-closed seam missing {required}")
    if "dsp54_diag_private_observation_audit_init();" not in lifecycle:
        errors.append("dsp54_bridge_lifecycle.c: runtime observation audit is not initialized")
    if errors:
        print("FAIL private-observation-boundary")
        for error in errors:
            print(f"- {error}")
        return 1

    print("PASS private-observation-boundary")
    print("invariants=board-access-through-device,portable-cpu-no-host-dependencies,"
          "private-observation-and-mutation-fail-closed,rf-peek-only,audits-initialized")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
