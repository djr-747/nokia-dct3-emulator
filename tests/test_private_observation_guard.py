#!/usr/bin/env python3
"""Negative fixtures for the device and CPU observation boundary."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tools.guards.check_private_observations import (
    CPU, DSP_C54X, bridge_state_errors, cpu_boundary_errors,
    observation_errors, p39_trace_errors, sanctioned_ranges,
)


class ObservationTests(unittest.TestCase):
    diag = (DSP_C54X / "dsp54_bridge_diag.c").read_text()

    def test_current_gates(self):
        self.assertEqual([], observation_errors(self.diag))

    def test_out_of_scope_read(self):
        self.assertTrue(observation_errors(self.diag + "void f() { dsp54_status(d, out); }"))

    def test_raw_access_before_check(self):
        for statement in ("dsp54_status(dsp, out);", "dsp54_data_peek(dsp, addr);",
                          "m->cur_io_pc;", "dsp->chip.data[addr] = value;"):
            with self.subTest(statement=statement):
                source = self.diag.replace("    dsp54_diag_private_observation_audit_init();",
                                           "    " + statement)
                source = source.replace("    if (!private_mutation_admit())",
                                        "    " + statement + "\n    if (!private_mutation_admit())")
                self.assertTrue(observation_errors(source))

    def test_redaction_not_optional(self):
        for text in ("memset(out, 0, sizeof *out);", "memset(row, 0, sizeof *row);",
                     "!image_bound || ", "!g_private_mutation_unlocked"):
            with self.subTest(text=text):
                self.assertTrue(observation_errors(self.diag.replace(text, "")))

    def test_no_board_backdoor(self):
        self.assertFalse(bridge_state_errors("dsp54_hpi_read(d, addr);", "board.c"))
        for text in ("d->chip.cpu.pc", "(*d).chip.data[4]", "C54 *p;", "Mad2Dsp *m;"):
            with self.subTest(text=text):
                self.assertTrue(bridge_state_errors(text, "board.c"))

    def test_no_host_dependencies_in_cpu(self):
        path = CPU / "run.c"
        self.assertFalse(cpu_boundary_errors('#include "c54.h"', path, CPU))
        for text in ('#include "../other.h"', '#include <stdio.h>', 'getenv("TRACE");',
                     "cobba_rf_time(x);", "#ifdef DSP54_TEST_HOOKS", "fprintf(f, s);"):
            with self.subTest(text=text):
                self.assertTrue(cpu_boundary_errors(text, path, CPU))

    def test_p39_observation_is_bounded(self):
        source = (DSP_C54X / "dsp54_bridge_cobba.c").read_text()
        self.assertEqual([], p39_trace_errors(source))
        for text in ("!g_hot_env.p39trace_on || ", "!g_hot_env.p39trace_left || ",
                     "--g_hot_env.p39trace_left;", " || !ctx->dsp"):
            with self.subTest(text=text):
                self.assertTrue(p39_trace_errors(source.replace(text, "")))
        self.assertTrue(p39_trace_errors(source + "dsp54_diag_p39_local_observe(d, v, p);"))

    def test_measurement_engine_can_only_set_bits(self):
        path = "src/dsp/c54x/dsp54_bridge_cobba.c"
        body = "void cobba_meas_engine_drain(void) { dsp54_daram_set_bits(d,a,b); }"
        self.assertEqual([(1, 1, "dsp54_daram_set_bits")], sanctioned_ranges(body, path))
        with self.assertRaises(RuntimeError):
            sanctioned_ranges(body.replace("_drain", "_other"), path)


if __name__ == "__main__":
    unittest.main()
