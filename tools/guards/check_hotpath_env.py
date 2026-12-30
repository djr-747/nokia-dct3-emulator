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


def check_environment_free(paths: list[Path]) -> list[str]:
    errors = []
    lookup = re.compile(r"\b(?:getenv|secure_getenv|dsp54_faithful)\s*\(")
    for path in paths:
        source = path.read_text(encoding="utf-8")
        for match in lookup.finditer(source):
            errors.append(f"{path}:{line_number(source, match.start())}: environment lookup")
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
    errors.extend(check_environment_free(paths))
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
        "--bridge-inputs",
        type=Path,
        default=Path("src/harness/diagnostics/dsp54_bridge_inputs.c"),
        help="C54x host observation settings",
    )
    parser.add_argument(
        "--boot-trace",
        type=Path,
        default=Path("tools/boot_trace_loop.c"),
        help="native boot-trace interpreter",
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
        cobba_start, cobba_end = function_span(cobba, "void rf_lazy(CobbaRfOwner *owner)")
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
                    'dsp54_faithful("DSP54_COBBA")',
                    'dsp54_faithful("DSP54_RF_CAPTURE_SETUP32")',
                    'dsp54_bridge_inputs(',
                ),
            )
        )
        # A lookup in a bridge event handler fails even if the host reads it too.
        for path, owner in ((args.lifecycle, "void hot_env_lazy"),
                            (args.bridge_inputs, "Dsp54HotEnv dsp54_bridge_inputs")):
            errors.extend(check_file(path, owner, (
                'getenv("DSP54_RF_CAPTURE_SETUP32_TRACE")',
                'getenv("DSP54_P39TRACE_FN")',
                'getenv("DSP54_P39TRACE_HOST")',
                'getenv("DSP54_CTSILEDGER")',
                'getenv("DSP54_CTSI_INT2_WINDOW")',
                'getenv("DSP54_CTSI_PORT0ETRACE")',
                'getenv("DSP54_CTSI_PORT0FTRACE")',
                'getenv("DSP54_P03_CLOSE_TRACE")',
                'getenv("DSP54_RX_ADMISSION_TRACE")',
            )))
        # Check the interpreter and its helpers, including alternate paths
        # supplied by tests. Only the configuration loader may read the environment.
        function_span(args.boot_trace.read_text(encoding="utf-8"), "BootTracePhase boot_trace_execute(")
        native = set(args.boot_trace.parent.glob("boot_trace*.[ch]"))
        native.discard(args.boot_trace.parent / "boot_trace_config.c")
        native.add(args.boot_trace)
        errors.extend(check_environment_free(sorted(native)))
        # The dispatcher and its clocks read only resolved settings.
        errors.extend(check_environment_free([
            args.tick,
            args.tick.with_name("dsp54_bridge_frame.c"),
            args.tick.with_name("dsp54_bridge_grant.c"),
            args.tick.with_name("dsp54_bridge_tick_quiet.c"),
        ]))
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
        "tick-cpu-and-chip-environment-free,"
        "c54x-lean-default-diagnostic-opt-in"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
