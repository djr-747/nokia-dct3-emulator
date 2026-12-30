"""Check the DSP boundary after stripping C comments and literals."""
from __future__ import annotations

import re
from pathlib import Path

# Each entry admits one first parameter at its own path. A forward
# declaration is a separate allowance. Neither covers a local or field.
_HLE = {
    "dsp_msid_override", "rom4_queue_incoming_page", "rom6_reset",
    "rom6_queue_incoming_call", "rom6_queue_incoming_sms", "rom6_queue_incoming_sms_bin",
}
_ADAPTERS = {
    "src/dsp/hle/hle_compat.c": _HLE | {"rom6_incoming_target"},
    "src/dsp/hle/handset.h": _HLE,
    "src/dsp/host/dsp54_rx_conjugation_control.h": {"dsp54_diag_rx_conjugation_request"},
}
_FORWARD_DECLARATIONS = {
    "src/dsp/hle/handset.h",
    "src/dsp/host/dsp54_rx_conjugation_control.h",
}
_FIRST_PARAMETER = re.compile(r"\b(\w+)\s*\(\s*(?:const\s+)?(?:struct\s+)?(Mad2)\s*\*")
_FORWARD = re.compile(r"(?m)^[ \t]*struct\s+(Mad2)\s*;")

# DSP code may pass a radio port and read its facts, never extract a device.
DSP_RAW_RF = r'\b(?:CobbaRfState|DspRadioEndpoint|rf_endpoint)\b'
HLE_RAW_RF = DSP_RAW_RF + r'|\brf\s*->|(?:->|\.)\s*rf\b'


def unexpected_machine_references(path: str, code: str):
    allowed = set()
    if path in _FORWARD_DECLARATIONS and (forward := _FORWARD.search(code)):
        allowed.add(forward.start(1))
    names = set(_ADAPTERS.get(path, ()))
    if names:
        for parameter in _FIRST_PARAMETER.finditer(code):
            if parameter[1] in names:
                names.remove(parameter[1])
                allowed.add(parameter.start(2))
    for token in re.finditer(r"\bMad2\b", code):
        if token.start() not in allowed:
            yield code.count("\n", 0, token.start()) + 1


def check(root: Path, chk, files: list[str], owner_of: dict[str, str],
          read_source, strip_c_comments_and_strings) -> None:
    for path in sorted(files):
        component = owner_of.get(path)
        if component not in {"dsp-contract", "dsp-c54x", "dsp-hle"}:
            continue
        text = read_source(root, path)
        if text is None:
            chk.add(component, "inventory-error", path, 0, "unreadable in DSP scan")
            continue
        code = strip_c_comments_and_strings(text)
        if component != "dsp-c54x":
            for line in unexpected_machine_references(path, code):
                chk.add(component, "dsp-machine-adapter", path, line,
                        "Mad2 reference outside a declared adapter")
        if path == "src/dsp/c54x/dsp54_bridge_snapshot.c":
            code = re.sub(r"(?m)^[ \t]*CLEAR_HOST\(tick_svc\.radio\.rf_endpoint\);[ \t]*$", "", code)
        hle = component == "dsp-hle"
        rule = "hle-raw-rf-quarantine" if hle else "dsp-radio-boundary"
        for hit in re.finditer(HLE_RAW_RF if hle else DSP_RAW_RF, code):
            token = "".join(hit.group().split())
            if path == "src/dsp/host/dsp_radio.h" and token != "CobbaRfState":
                continue
            chk.add(component, rule, path, code.count("\n", 0, hit.start()) + 1,
                    f"raw radio access {token!r}")
