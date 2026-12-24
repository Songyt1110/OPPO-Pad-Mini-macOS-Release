#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Host unit tests for scripts/audit_oppo_dts_specs.py (L0 hardware DTS spec cross-checker)."""
from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import audit_oppo_dts_specs as dts_audit  # noqa: E402


class AuditOppoDtsSpecsTests(unittest.TestCase):
    def test_repo_prod_and_sim_gpu_opps_match_exact_17_levels(self) -> None:
        prod = dts_audit.parse_prod_gpu_opps_mhz(ROOT / "board/opd2515/package/Opd2515GpuProbe.cpp")
        sim = dts_audit.parse_sim_gpu_opps_mhz(ROOT / "tests/power_thermal_sim_host_test.cpp")
        self.assertEqual(len(prod), 17)
        self.assertEqual(prod[0], 195)
        self.assertEqual(prod[-1], 1225)
        self.assertEqual(
            prod,
            [195, 301, 403, 500, 589, 646, 714, 732, 795, 826, 891, 925, 975, 1025, 1075, 1150, 1225],
        )
        self.assertEqual(sim, prod, "L0 simulator kGpuOppsMhz must stay bit-for-bit aligned with kAlorGpuOpps")

    def test_parse_dts_gpu_freqs_hex_and_decimal(self) -> None:
        sample_dts = """
        qcom,gpu-pwrlevel@0 { qcom,gpu-freq = <0x49040440>; }; /* 1225 MHz */
        qcom,gpu-pwrlevel@1 { qcom,gpu-freq = <1150000000>; }; /* 1150 MHz */
        qcom,gpu-pwrlevel@16 { qcom,gpu-freq = <0xb9f76c0>; }; /* 195 MHz */
        """
        self.assertEqual(dts_audit.parse_dts_gpu_freqs_mhz(sample_dts), [195, 1150, 1225])

    def test_audit_graceful_skip_when_capture_absent_and_strict_failure(self) -> None:
        with tempfile.TemporaryDirectory(prefix="opd-dts-empty-") as td:
            empty_cap = Path(td) / "capture"
            empty_cap.mkdir()
            res = dts_audit.run_audit(capture_dir=empty_cap)
            self.assertTrue(res["ok"], res)
            self.assertTrue(res["prod_vs_sim_match"])
            self.assertEqual(res["live_dts"]["status"], "SKIP")
            self.assertEqual(res["oppo_kernel"]["status"], "SKIP")

            res_strict = dts_audit.run_audit(capture_dir=empty_cap, require_oppo_kernel=True)
            self.assertFalse(res_strict["ok"])
            self.assertEqual(res_strict["oppo_kernel"]["status"], "FAIL")

    def test_audit_detects_live_dts_mismatch_and_validates_synthetic_oppo_kernel(self) -> None:
        prod = dts_audit.parse_prod_gpu_opps_mhz(ROOT / "board/opd2515/package/Opd2515GpuProbe.cpp")
        with tempfile.TemporaryDirectory(prefix="opd-dts-synth-") as td:
            cap = Path(td) / "capture"
            cap.mkdir()

            # 1) Mismatched live.dts must fail
            (cap / "live.dts").write_text("qcom,gpu-freq = <195000000>;\nqcom,gpu-freq = <999000000>;\n", encoding="utf-8")
            bad = dts_audit.run_audit(capture_dir=cap)
            self.assertFalse(bad["ok"])
            self.assertEqual(bad["live_dts"]["status"], "FAIL")

            # 2) Matching live.dts + synthetic oppo-kernel DTS must pass
            dts_lines = "\n".join(f"qcom,gpu-freq = <{mhz * 1_000_000}>;" for mhz in reversed(prod)) + "\n"
            (cap / "live.dts").write_text(dts_lines, encoding="utf-8")

            oppo = cap / "oppo-kernel"
            for repo_name in dts_audit.OPPO_KERNEL_REPOS:
                (oppo / repo_name).mkdir(parents=True)
            dts_target = oppo / "android_kernel_modules_and_devicetree_oppo_sm8845/qcom/canoe-gpu.dtsi"
            dts_target.parent.mkdir(parents=True)
            dts_target.write_text(dts_lines, encoding="utf-8")

            ok_res = dts_audit.run_audit(capture_dir=cap, require_live_dts=True, require_oppo_kernel=True)
            self.assertTrue(ok_res["ok"], ok_res)
            self.assertEqual(ok_res["live_dts"]["status"], "PASS")
            self.assertEqual(ok_res["oppo_kernel"]["status"], "PASS")
            self.assertTrue(ok_res["oppo_kernel"]["dts_gpu_opp_match"])
            self.assertEqual(ok_res["oppo_kernel"]["matched_dts"], ["qcom/canoe-gpu.dtsi"])


if __name__ == "__main__":
    unittest.main()
