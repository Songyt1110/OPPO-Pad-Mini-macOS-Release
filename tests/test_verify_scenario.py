#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Host unit tests for scripts/verify_scenario.py (Scenarios A-J)."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import probe_suite as ps
import verify_scenario as vs


class VerifyScenarioTests(unittest.TestCase):
    def test_all_ten_scenarios_have_valid_l3_suites(self) -> None:
        codes = [s.code for s in vs.SCENARIOS]
        self.assertEqual(codes, list("ABCDEFGHIJ"))
        for sc in vs.SCENARIOS:
            self.assertEqual(vs.lookup_scenario(sc.code), sc)
            self.assertEqual(vs.lookup_scenario(sc.slug), sc)
            spec = ps.resolve_suite_spec(sc.l3_suite)
            self.assertGreater(len(spec.probes), 0)

    def test_detect_scenarios_from_paths(self) -> None:
        matched = vs.match_scenarios_for_paths([
            "board/opd2515/package/Opd2515Bluetooth.c",
            "tools/tablet/OPDUnlock/OPDUnlockSystem.h",
            "board/opd2515/package/Opd2515ThermalPower.cpp",
            "board/opd2515/package/Opd2515Camera.cpp",
            "tests/test_verify_scenario.py",
        ])
        codes = {s.code for s in matched}
        self.assertTrue({"A", "C", "D", "H", "J"}.issubset(codes))

    def test_scenarios_d_and_e_include_gate_c(self) -> None:
        d_cmds = [label for label, _ in vs.lookup_scenario("D").l0_commands]
        e_cmds = [label for label, _ in vs.lookup_scenario("E").l0_commands]
        f_spec = vs.lookup_scenario("F")
        f_cmds = [label for label, _ in f_spec.l0_commands]
        self.assertIn("public_gate_c_power", d_cmds)
        self.assertIn("oppo_dts_spec_audit", d_cmds)
        self.assertIn("public_gate_c_lpm", e_cmds)
        self.assertIn("oppo_dts_spec_audit", f_cmds)
        self.assertIn("capture/oppo-kernel/", f_spec.l1_hint)

    def test_dry_run_all_l0(self) -> None:
        res = vs.run_scenario_l0(list(vs.SCENARIOS), dry_run=True)
        self.assertTrue(res["ok"])
        self.assertEqual(len(res["scenarios"]), 10)
        self.assertGreater(len(res["steps"]), 10)


if __name__ == "__main__":
    unittest.main()
