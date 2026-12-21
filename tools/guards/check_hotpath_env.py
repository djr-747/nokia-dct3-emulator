#!/usr/bin/env python3
"""Guard the RF/C54x hot paths against uncached environment probes.

The native replay environment is run-stable.  Environment parsing belongs in a
once-per-run initializer; a diagnostic lookup from a sample, arm, tick, or HPI
write path changes both cost and (when tracing is enabled) the timing being
measured.  This checker deliberately covers only the knobs whose ownership is
currently part of the 5110 hardware-contract boundary; it does not claim that
every optional legacy diagnostic in the bridge is hot-path relevant.
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path


def brace_span(source: str, start: int) -> tuple[int, int]:
    brace = source.find("{", start)
    if brace < 0:
        raise ValueError("missing opening brace")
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
                return start, index + 1
    raise ValueError("unterminated brace span")


def function_span(source: str, marker: str) -> tuple[int, int]:
    start = source.find(marker)
    if start < 0:
        raise ValueError(f"missing function marker: {marker}")
    return brace_span(source, start)


def line_number(source: str, offset: int) -> int:
    return source.count("\n", 0, offset) + 1


def occurrences(source: str, name: str) -> list[int]:
    return [match.start() for match in re.finditer(re.escape(name), source)]


def check_file(path: Path, owner: str, names: tuple[str, ...]) -> list[str]:
    source = path.read_text(encoding="utf-8", errors="replace")
    start, end = function_span(source, owner)
    errors: list[str] = []
    for name in names:
        for offset in occurrences(source, name):
            if not (start <= offset < end):
                errors.append(
                    f"{path}:{line_number(source, offset)}: {name} outside {owner}"
                )
    return errors


def check_no_occurrences_in_span(
    path: Path, marker: str, names: tuple[str, ...]
) -> list[str]:
    """Reject selected getenv calls in one hot-path block only.

    The boot trace intentionally has many one-shot environment reads during
    startup and in rare diagnostic branches.  This narrow check protects the
    ARM instruction loop without banning those legitimate reads elsewhere.
    """
    source = path.read_text(encoding="utf-8", errors="replace")
    start, end = function_span(source, marker)
    errors: list[str] = []
    for name in names:
        needle = f'getenv("{name}")'
        for offset in occurrences(source, needle):
            if start <= offset < end:
                errors.append(
                    f"{path}:{line_number(source, offset)}: {needle} inside {marker}"
                )
    return errors


def check_dsp_execution(cpu: Path, device: Path) -> list[str]:
    """No runtime environment lookups in either DSP or the shared CPU."""
    errors = []
    for path in (cpu / "run.c", device / "dsp54_device.c",
                 device / "chips/baseband/mad2_dsp.c", device / "chips/vc5416/vc5416.c"):
        if not path.is_file():
            errors.append(f"{path}: missing execution source")
    paths = [device / "dsp54_device.c"]
    for folder in (cpu, device / "chips", device / "mu4"):
        paths.extend(p for p in folder.rglob("*") if p.suffix in (".c", ".h", ".inc"))
    for path in paths:
        source = path.read_text(encoding="utf-8")
        for match in re.finditer(r"\b(?:getenv|secure_getenv)\s*\(", source):
            errors.append(f"{path}:{line_number(source, match.start())}: environment lookup")
    return errors


def check_bridge_build(makefile: Path) -> list[str]:
    """Bridge diagnostics stay opt-in and separate from execution."""
    errors = []
    mk = makefile.read_text(encoding="utf-8")
    for needle in (
        "C54X_BUILD ?= lean",
        "ifeq ($(C54X_BUILD),diag)",
        "C54X_DIAG=1",
        "-DC54X_DIAGNOSTIC_BUILD=1",
        "-DC54X_DIAGNOSTIC_BUILD=0",
    ):
        if needle not in mk:
            errors.append(f"{makefile}: missing C54x build selector: {needle}")
    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--cobba",
        type=Path,
        default=Path("src/hw/cobba/cobba.c"),
        help="RF source implementation",
    )
    parser.add_argument(
        "--bridge",
        type=Path,
        default=Path("src/dsp/c54x/mad2_dsp_c54x.c"),
        help="native C54x bridge implementation",
    )
    parser.add_argument(
        "--lifecycle",
        type=Path,
        default=Path("src/dsp/c54x/dsp54_bridge_lifecycle.c"),
        help="C54x backend lifecycle/config TU (owns hot_env_lazy)",
    )
    parser.add_argument(
        "--boot-trace",
        type=Path,
        default=Path("tools/boot_trace.c"),
        help="native boot-trace frontend implementation",
    )
    parser.add_argument(
        "--ctsi",
        type=Path,
        default=Path("src/dsp/c54x/dsp54_bridge_ctsi.c"),
        help="CTSI epoch/counter implementation (machine time port)",
    )
    parser.add_argument(
        "--cpu",
        type=Path,
        default=Path("src/lib/c54"),
        help="portable C54 interpreter directory",
    )
    parser.add_argument(
        "--tick",
        type=Path,
        default=Path("src/dsp/c54x/dsp54_bridge_tick.c"),
        help="C54x per-step tick implementation (c54x_tick)",
    )
    args = parser.parse_args()

    try:
        errors = []
        # All RF waveform, alignment, FIFO and refinement knobs are parsed by
        # rf_lazy(); no getenv call is permitted in the sample/arm functions.
        # The co-sim sub-knob resolver is init-time configuration policy with
        # a single definition (Phase 9.1 moved it out of the header), not a
        # hot-path sample — its own span is exempt.
        cobba = args.cobba.read_text(encoding="utf-8", errors="replace")
        cobba_start, cobba_end = function_span(cobba, "uint32_t *lcg) {")
        knob_start, knob_end = function_span(
            cobba, "int dsp54_cosim_subknob_enabled(const char *name)")
        for offset in occurrences(cobba, 'getenv("'):
            if (cobba_start <= offset < cobba_end) or (
                knob_start <= offset < knob_end
            ):
                continue
            errors.append(
                f"{args.cobba}:{line_number(cobba, offset)}: getenv outside rf_lazy"
            )

        # CTSI machine-time port (refactor Phase 9.2): the drained TU reads
        # whole-machine time only inside the stamp constructor.  Everything
        # below the entry boundary (fixed DspOps/HPI ABIs in tick/ports, plus
        # timestamp-only trace decor) is out of scope for this check by
        # design — see the Phase 9.2 exit record, not an allowlist here.
        ctsi = args.ctsi.read_text(encoding="utf-8", errors="replace")
        port_start, port_end = function_span(
            ctsi, "Dsp54MachineStamp dsp54_machine_stamp(")
        for needle in ("m->rtc_mono", "m->dsp_steps"):
            for offset in occurrences(ctsi, needle):
                if not (port_start <= offset < port_end):
                    errors.append(
                        f"{args.ctsi}:{line_number(ctsi, offset)}: machine time outside stamp port"
                    )

        errors.extend(
            check_file(
                args.lifecycle,
                "void hot_env_lazy",
                (
                    'getenv("DSP54_HIWIN")',
                    'getenv("DSP54_XCCHCAP")',
                    'getenv("DSP54_SCHTASK2")',
                    'getenv("DSP54_RF_RESET_BCCHPHASE")',
                    'getenv("DSP54_EQCLEAR1984")',
                    'getenv("DSP54_EQCLEAR_N")',
                    'getenv("DSP54_EQSET1987")',
                ),
            )
        )
        errors.extend(
            check_no_occurrences_in_span(
                args.boot_trace,
                # boot_trace keeps the step/budget counters in its run state;
                # protect the actual interpreter loop rather than an obsolete
                # pre-state-extraction spelling.
                "for (; run->steps < run->budget",
                ("POKE2", "GETSTR", "GETSTRN", "WATCHMAX"),
            )
        )
        # c54x_tick runs once per ARM step: any getenv in its span must
        # be resolved once into a static.  STALL_DIAG is the known TEMP-DIAG
        # probe here (callgrind showed 3M calls / 3M warm steps, ~7.8%).
        tick = args.tick.read_text(encoding="utf-8", errors="replace")
        uncached = tick.replace('sd_cached = getenv("STALL_DIAG")', "")
        if 'getenv("STALL_DIAG")' in uncached:
            errors.append(
                f"{args.tick}: STALL_DIAG env lookup is not cached (per-step getenv)"
            )

        errors.extend(check_dsp_execution(args.cpu, args.bridge.parent))
        errors.extend(check_bridge_build(Path("Makefile")))
    except (OSError, ValueError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 2

    if errors:
        print("FAIL hotpath-env")
        for error in errors:
            print(f"- {error}")
        return 1

    print("PASS hotpath-env")
    print(
        "invariants=rf-getenv-only-in-rf_lazy-plus-subknob-resolver,ctsi-time-only-via-stamp-port,"
        "c54x-contract-knobs-only-in-hot_env_lazy,"
        "boot-trace-loop-knobs-cached,"
        "cpu-and-chip-environment-free,"
        "c54x-lean-default-diagnostic-opt-in"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
