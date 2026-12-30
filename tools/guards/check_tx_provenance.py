#!/usr/bin/env python3
"""Pin the 5110 TX-lane exception and reject other private TX oracles.

The lane collector consumes resident DSP stores at 0x0284..0x028b. No exact
MAD2/LEAD HPI programmer document exists in the evidence set, and no hardware
evidence proves those lanes are non-HPI/peripheral shared, so they are the
explicit address-level exception retained by canonical code. The private
0x1838/0x195e/0x195f/0x1967 RACH tuple is not exempt and must not feed RF
behaviour.

The MCU/DSP shared range is only an empirical address correlation. This guard
does not claim a complete silicon HPI decode. It pins the exception narrowly:
P39 block commit plus lane address/old/new values, with no PC/descriptor/mode.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
BRIDGE = ROOT / "src/dsp/c54x"
PRODUCTION_SOURCES = (
    "dsp54_bridge_ctsi.c",
    "dsp54_bridge_frame.c",
    "dsp54_bridge_tick.c",
    "dsp54_bridge_grant.c",
    "dsp54_bridge_cobba.c",
    "dsp54_bridge_ports.c",
    "dsp54_bridge_irq.c",
    "dsp54_bridge_rx.c",
    "dsp54_bridge_rx_control.c",
    "dsp54_rx_sequence.c",
    "dsp54_tx_port.c",
    "dsp54_bridge_lifecycle.c",
    "dsp54_bridge_snapshot.c",
    "dsp54_bridge_hpi.c",
    "mad2_dsp_c54x.c",
)
FORBIDDEN_PRODUCERS = ("cobba_rf_rach_request",)


def calls(source: str, name: str) -> list[int]:
    return [
        source.count("\n", 0, match.start()) + 1
        for match in re.finditer(rf"\b{re.escape(name)}\s*\(", source)
    ]


def main() -> int:
    errors: list[str] = []
    for name in PRODUCTION_SOURCES:
        path = BRIDGE / name
        try:
            source = path.read_text(encoding="utf-8", errors="replace")
        except OSError as exc:
            print(f"FAIL 5110-tx-provenance: {exc}", file=sys.stderr)
            return 2
        for producer in FORBIDDEN_PRODUCERS:
            for line in calls(source, producer):
                errors.append(
                    f"{path.relative_to(ROOT)}:{line}: non-exempt private TX producer {producer}"
                )

        # The only allowed production callback is the exact P39 TX-lane arm.
        for match in re.finditer(r"\.block_commit_cb\s*=\s*([^;]+);", source):
            value = match.group(1).strip()
            if value != "cobba_p39_block_commit":
                line = source.count("\n", 0, match.start()) + 1
                errors.append(
                    f"{path.relative_to(ROOT)}:{line}: production P39 callback={value}"
                )

    tick = (BRIDGE / "dsp54_bridge_tick.c").read_text(
        encoding="utf-8", errors="replace"
    )
    if len(calls(tick, "cobba_rf_rach_service_ctx")) != 1:
        errors.append(
            "dsp54_bridge_tick.c: expected one service-only RACH lifecycle call"
        )

    lifecycle = (BRIDGE / "dsp54_bridge_lifecycle.c").read_text(
        encoding="utf-8", errors="replace"
    )
    # Context create lives in the flipped allocator; reset rebinds in
    # lifecycle; snapshot load rebinds in the snapshot owner.
    lifecycle_binds = len(re.findall(
        r"\.block_commit_cb\s*=\s*cobba_p39_block_commit\s*;", lifecycle
    ))
    backend_src = (BRIDGE / "mad2_dsp_c54x.c").read_text(
        encoding="utf-8", errors="replace"
    )
    backend_binds = len(re.findall(
        r"\.block_commit_cb\s*=\s*cobba_p39_block_commit\s*;", backend_src
    ))
    snapshot_src = (BRIDGE / "dsp54_bridge_snapshot.c").read_text(
        encoding="utf-8", errors="replace"
    )
    snapshot_binds = len(re.findall(
        r"\.block_commit_cb\s*=\s*cobba_p39_block_commit\s*;", snapshot_src
    ))
    if lifecycle_binds != 1 or backend_binds != 1 or snapshot_binds != 1:
        errors.append(
            "create (mad2_dsp_c54x.c), reset (lifecycle), and load (snapshot) "
            "must each bind the P39 lane callback exactly once"
        )

    backend = (BRIDGE / "mad2_dsp_c54x.c").read_text(
        encoding="utf-8", errors="replace"
    )
    if len(calls(backend, "cobba_rf_tx_lanes_data_write")) != 1:
        errors.append(
            "mad2_dsp_c54x.c: expected one address-level TX-lane data producer"
        )

    txlanes = (BRIDGE / "dsp54_bridge_txlanes.c").read_text(
        encoding="utf-8", errors="replace"
    )
    if len(calls(txlanes, "cobba_rf_tx_lanes_p39_arm")) != 1:
        errors.append(
            "dsp54_bridge_txlanes.c: expected one P39 transaction-arm lane callback"
        )
    commit = re.search(
        r"void\s+cobba_p39_block_commit\s*\([^)]*\)\s*\{(?P<body>.*?)\n\}",
        txlanes,
        re.DOTALL,
    )
    if not commit or re.search(
        r"\b(dsp54_diag_|dsp54_status|dsp54_data_peek|cobba_rf_contract_state)\w*\s*\(",
        commit.group("body") if commit else "",
    ):
        errors.append(
            "dsp54_bridge_txlanes.c: P39 lane arm must remain address-level only"
        )

    hpi_header = (BRIDGE / "dct3_dsp54.h").read_text(
        encoding="utf-8", errors="replace"
    )
    for required in (
        "0x0800..0x0FFF",
        "0x10000..0x10FFF",
        "No exact MAD2/LEAD HPI",
        "Empirically correlated",
    ):
        if required not in hpi_header:
            errors.append(f"dct3_dsp54.h: missing bounded-correlation note {required!r}")

    if errors:
        print("FAIL 5110-tx-provenance")
        for error in errors:
            print(f"- {error}")
        return 1

    print("PASS 5110-tx-provenance")
    print(
        "invariants=tx-lane-exception-production-bound,private-rach-producer-test-only,"
        "p39-address-level-only,rach-service-only,hpi-correlation-bounded"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
