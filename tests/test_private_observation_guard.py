#!/usr/bin/env python3
"""Focused shape tests for the private COREPCWHEN observer binding guard."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tools.guards.check_private_observations import core_observer_binding_errors


DIAG = """
void dsp54_diag_install_core_observers(Dsp54RfProtocol selected_protocol) {
    C54xHostDiagOps ops = {
        .core_pointer_clock = dsp54_diag_core_pointer_clock_stamp,
    };
    dsp54_core_pointer_observer_bind(&ops, selected_protocol);
    c54x_set_host_diag_ops(&ops);
}
"""

LIFECYCLE = """
void c54x_lazy_init(void) {
    if (dsp54_bridge_load_selected_image(&selection) != 0) {
        return;
    }
    image = loaded.image;
    dsp54_diag_install_core_observers(
        loaded.image ? loaded.image->protocol : DSP54_RF_PROTOCOL_UNKNOWN);
}
int dsp54_diag_core_pointer_clock_stamp(uint64_t *dsp_steps,
                                        uint64_t *host_cycle) {
    Dsp54BridgeCtx *active_ctx = dsp54_bridge_active_ctx();
    if (!active_ctx || !active_ctx->owner || !dsp_steps || !host_cycle) return 0;
    *dsp_steps = dsp54_machine_stamp(active_ctx->owner).dsp_steps;
    *host_cycle = active_ctx->sem.host_cycle;
    return 1;
}
"""

OBSERVER = """
void dsp54_core_pointer_observer_bind(C54xHostDiagOps *ops,
                                      Dsp54RfProtocol selected_protocol) {
    if (!ops)
        return;
    ops->core_rom6_profile =
        (uint8_t)(selected_protocol == DSP54_RF_PROTOCOL_ROM6);
    ops->core_pointer_observe = dsp54_diag_core_pointer_observe_profile;
}
"""

EMIT = """
void c54x_corepcwhen_emit(void) {
    C54xCorePointerDecision decision = host_diag->core_pointer_observe(
        state, &observation, host_diag->core_rom6_profile != 0u);
    if (decision == C54X_CORE_POINTER_REDACT) {
        fprintf(stderr, "observation=redacted");
        continue;
    }
    if (decision == C54X_CORE_POINTER_ROM6_RSSI_BRANCH_INPUT) {
        int clock_valid = host_diag->core_pointer_clock(&dsp_steps, &host_cycle);
        fprintf(stderr, "dsp_steps_valid host_cycle_valid");
        continue;
    }
}
"""


def check(
    *, diag: str = DIAG, lifecycle: str = LIFECYCLE,
    observer: str = OBSERVER, emit: str = EMIT,
) -> list[str]:
    return core_observer_binding_errors(diag, lifecycle, observer, emit)


class PrivateObserverBindingTests(unittest.TestCase):
    def test_selected_protocol_and_clock_callback_path_passes(self) -> None:
        self.assertEqual(check(), [])

    def test_lifecycle_must_install_the_loaded_protocol_after_successful_load(self) -> None:
        broken = LIFECYCLE.replace(
            "loaded.image ? loaded.image->protocol : DSP54_RF_PROTOCOL_UNKNOWN",
            "selection.protocol",
        )
        self.assertTrue(any("loaded.image->protocol" in error for error in check(lifecycle=broken)))

    def test_lifecycle_must_not_install_inside_failed_load_branch(self) -> None:
        broken = LIFECYCLE.replace(
            "        return;\n    }\n    image = loaded.image;",
            "        dsp54_diag_install_core_observers(loaded.image->protocol);\n"
            "        return;\n    }\n    image = loaded.image;",
        )
        self.assertTrue(any("successful image load" in error for error in check(lifecycle=broken)))

    def test_lifecycle_must_not_bind_unknown_for_a_loaded_image(self) -> None:
        broken = LIFECYCLE.replace(
            "loaded.image ? loaded.image->protocol : DSP54_RF_PROTOCOL_UNKNOWN",
            "loaded.image ? DSP54_RF_PROTOCOL_UNKNOWN : loaded.image->protocol",
        )
        self.assertTrue(any("loaded.image->protocol" in error for error in check(lifecycle=broken)))

    def test_profile_binding_must_match_exact_rom6(self) -> None:
        broken = OBSERVER.replace("selected_protocol == DSP54_RF_PROTOCOL_ROM6", "selected_protocol != DSP54_RF_PROTOCOL_ROM6")
        self.assertTrue(any("select exact ROM6" in error for error in check(observer=broken)))

    def test_clock_callback_must_stay_inside_unredacted_rom6_row(self) -> None:
        broken = EMIT.replace(
            'fprintf(stderr, "observation=redacted");',
            'host_diag->core_pointer_clock(&dsp_steps, &host_cycle);',
        )
        self.assertTrue(any("redacted rows must not sample" in error for error in check(emit=broken)))

    def test_clock_adapter_uses_active_owner_stamp_and_cycle(self) -> None:
        broken = LIFECYCLE.replace(
            "dsp54_machine_stamp(active_ctx->owner).dsp_steps", "active_ctx->dsp_steps"
        )
        self.assertTrue(any("canonical clock" in error for error in check(lifecycle=broken)))


if __name__ == "__main__":
    unittest.main()
