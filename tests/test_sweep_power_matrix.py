#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Host unit tests for scripts/sweep_power_matrix.py (including L-17 IFPC GX=0 filter)."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import sweep_power_matrix as spm


class SweepPowerMatrixTests(unittest.TestCase):
    def test_parse_real_sys_snap_and_cooldown_gate(self) -> None:
        # Matches real Opd2515ThermalPower.cpp `[sys] snap:` field names (`bat_c=`, `gpu_gx=`, `dischg=`)
        ln = "[sys] snap: uptime_ms=102400 tsens_max_c=37.4 bat_c=32.8 dischg=1 power_mw=2450 gpu_gx=1 gpu_mhz=310 smmu_err=0"
        s = spm.parse_sys_snap_line(ln)
        self.assertIsNotNone(s)
        self.assertAlmostEqual(s.tsens_max_c, 37.4)
        self.assertAlmostEqual(s.shell_c, 32.8)
        self.assertAlmostEqual(s.power_mw, 2450.0)
        self.assertEqual(s.gpu_gx, 1)
        self.assertEqual(s.smmu_err, 0)
        self.assertTrue(spm.is_thermally_cooled(s, max_tsens_c=38.0, max_shell_c=34.0))
        self.assertFalse(spm.is_thermally_cooled(s, max_tsens_c=36.0, max_shell_c=34.0))

    def test_l17_ifpc_gx0_excluded_and_thermal_gate_timeout_fails(self) -> None:
        s_active = spm.parse_sys_snap_line("[sys] snap: tsens_max_c=40.0 bat_c=33.0 dischg=1 power_mw=3000 gpu_gx=1 gpu_mhz=646 smmu_err=0")
        s_ifpc   = spm.parse_sys_snap_line("[sys] snap: tsens_max_c=39.0 bat_c=33.0 dischg=1 power_mw=2100 gpu_gx=0 gpu_mhz=0 smmu_err=0")
        s_fault  = spm.parse_sys_snap_line("[sys] snap: tsens_max_c=42.0 bat_c=33.5 dischg=1 power_mw=3200 gpu_gx=1 gpu_mhz=495 smmu_err=1")
        assert s_active is not None and s_ifpc is not None and s_fault is not None

        # L-17: gpu_gx=0 sample (0 MHz) MUST be excluded so active GPU avg remains 646.0 MHz, not 323.0 MHz!
        rep_ok = spm.summarize_samples("ifpc_cfg", [s_active, s_ifpc], thermal_gate_met=True)
        self.assertTrue(rep_ok["ok"])
        self.assertEqual(rep_ok["gpu_gx0_excluded"], 1)
        self.assertAlmostEqual(rep_ok["gpu_mhz"]["avg"], 646.0)

        # Thermal gate timeout MUST fail the point even with 0 SMMU errors!
        rep_hot = spm.summarize_samples("hot_gate", [s_active], thermal_gate_met=False)
        self.assertFalse(rep_hot["ok"])

        rep_bad = spm.summarize_samples("fault_cfg", [s_active, s_fault], thermal_gate_met=True)
        self.assertFalse(rep_bad["ok"])
        self.assertEqual(rep_bad["smmu_err_total"], 1)

        md = spm.format_matrix_markdown([rep_ok, rep_hot, rep_bad], cool_tsens_c=38.0, cool_shell_c=34.0)
        self.assertIn("TIMEOUT", md)
        self.assertIn("**PASS**", md)
        self.assertIn("**FAIL**", md)

    def test_emitted_exec_steps_parse_cleanly_under_usb_console_contract(self) -> None:
        all_steps = [
            ("sys snap", spm.SYS_SNAP_DONE_RX),
            *spm.RESTORE_STEPS,
            *[s for pt in spm.DEFAULT_MATRIX for s in pt["steps"]],
        ]
        for cmd, done_rx in all_steps:
            step_str = spm.format_exec_step(cmd, done_rx, 8.0)
            body = step_str.split(":", 1)[1]
            parts = body.split("::")
            self.assertEqual(len(parts), 3, f"Malformed step: {step_str}")
            self.assertGreater(float(parts[2]), 0.0)
        with self.assertRaises(ValueError):
            spm.format_exec_step("sys snap", r"\[sys\] snap:", 8.0)


if __name__ == "__main__":
    unittest.main()
