#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Host unit tests for scripts/nightly_thermal_battery.py and calibrate_thermal_model.py."""
from __future__ import annotations

import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import calibrate_thermal_model as cal
import nightly_thermal_battery as ntb


class NightlyThermalBatteryTests(unittest.TestCase):
    def test_parse_lpm_sleep_wake_and_nested_bench_stage7(self) -> None:
        sample = (
            "[pm] sleep WAKE OK dur=20s sleep_mw=385 chg_susp=1\n"
            "[lpm] rpmh-stats@0xc3f0000:\n"
            "  stat 'aosd': cnt=12 accum=4500ms\n"
            "  stat 'cxsd': cnt=18 accum=9200ms\n"
            "[lpm] cnts: wfi=100(10%) c4=900(85%) cl5=50(5%) ss3=0(0%)\n"
        )
        sw = ntb.parse_sleep_wake_line(sample, expected_dur=20)
        self.assertTrue(sw["woke"])
        self.assertEqual(sw["dur_s"], 20)
        self.assertAlmostEqual(sw["sleep_mw"], 385.0)

        parsed = ntb.parse_lpm_stats(sample)
        self.assertEqual(parsed["rpmh"]["aosd"]["cnt"], 12)
        self.assertEqual(parsed["rpmh"]["cxsd"]["accum_ms"], 9200)
        self.assertEqual(parsed["psci"]["c4"], 900)
        self.assertEqual(parsed["psci"]["c4_pct"], 85)

        nested_bench = {"tag": "t1", "metrics": {"power_idle_mw": 3120.5, "fps_p99_ms": 8.15}}
        m = ntb.extract_bench_stage7_metrics(nested_bench)
        self.assertAlmostEqual(m["power_idle_mw"], 3120.5)
        self.assertAlmostEqual(m["fps_p99_ms"], 8.15)

    def test_regression_guardrails_and_e2_escalation(self) -> None:
        good = {
            "bench_rc": 0,
            "power_idle_mw": 3100.0,
            "sleep_mw": 420.0,
            "tsens_max_c": 82.0,
            "fps_p99_ms": 8.10,
            "smmu_err": 0,
            "sleep_wake_fails": 0,
        }
        base = {"metrics": {"power_idle_mw": 3050.0, "sleep_mw": 400.0}}
        v_ok = ntb.evaluate_regressions(good, baseline=base, require_metrics=True)
        self.assertTrue(v_ok["ok"])
        self.assertFalse(v_ok["escalate_e2"])

        bad = dict(good, bench_rc=1, power_idle_mw=3350.0, sleep_mw=950.0, smmu_err=1)
        v_bad = ntb.evaluate_regressions(bad, baseline=base, require_metrics=True)
        self.assertFalse(v_bad["ok"])
        self.assertTrue(v_bad["escalate_e2"])
        self.assertGreaterEqual(len(v_bad["reasons"]), 4)

        # Missing both power metrics with require_metrics=True MUST fail!
        v_miss = ntb.evaluate_regressions({"bench_rc": 0}, require_metrics=True)
        self.assertFalse(v_miss["ok"])
        self.assertTrue(v_miss["escalate_e2"])

    def test_emitted_nightly_steps_parse_cleanly_under_usb_console_contract(self) -> None:
        all_steps = ntb.build_sleep_cycle_steps(20) + ntb.build_e2_escalation_steps()
        for cmd, done_rx, tsec in all_steps:
            step_str = ntb.sweep_mod.format_exec_step(cmd, done_rx, float(tsec))
            body = step_str.split(":", 1)[1]
            parts = body.split("::")
            self.assertEqual(len(parts), 3, f"Malformed step: {step_str}")
            self.assertGreater(float(parts[2]), 0.0)

    def test_rc_fitter_recovers_synthetic_ticks_trace(self) -> None:
        # Generate a deterministic synthetic 2-node RC ticks.jsonl and verify fit_from_android_bench()
        with tempfile.TemporaryDirectory(prefix="opd-cal-fit-") as td:
            wl_dir = Path(td) / "balanced" / "cpu_multi_180s"
            wl_dir.mkdir(parents=True)
            c_die, r_ds, c_shell, r_sa, t_amb = 2.0, 5.5, 120.0, 1.8, 25.0
            t_die, t_shell = 35.0, 30.0
            lines = []
            for step in range(40):
                p_soc = 7.0 if step >= 2 else 1.5
                p_tot_mw = (p_soc + 1.1) * 1000.0
                if step > 0:
                    for _ in range(20):
                        dt = 0.25
                        q_ds = (t_die - t_shell) / r_ds
                        q_sa = (t_shell - t_amb) / r_sa
                        t_die += ((p_soc - q_ds) / c_die) * dt
                        t_shell += ((q_ds - q_sa) / c_shell) * dt
                lines.append(json.dumps({
                    "host_ts": 1000.0 + step * 5.0,
                    "phase": "active" if step >= 2 else "pre",
                    "power": {"total_est_mw": p_tot_mw},
                    "thermal": {"tsens_max_c": round(t_die, 2), "board_ntc_c": round(t_shell, 2)},
                    "cpu": {"perf_cur_mhz": 2400.0, "prime_cur_mhz": 2200.0},
                    "gpu": {"gpu_mhz": 195.0},
                }))
            (wl_dir / "ticks.jsonl").write_text("\n".join(lines) + "\n", encoding="utf-8")

            model = cal.fit_from_android_bench(Path(td))
            self.assertEqual(model["source"], "fitted_from_capture_android_bench")
            self.assertLess(model["fit_rms_c"]["die_rms_c"], 2.0)
            self.assertLess(model["fit_rms_c"]["shell_rms_c"], 0.8)

            # Verify fallback returns independent deepcopy
            ref1 = cal.fit_from_android_bench(Path(td) / "nonexistent")
            ref1["rc"]["c_die_j_per_c"] = 999.0
            ref2 = cal.fit_from_android_bench(Path(td) / "nonexistent")
            self.assertNotEqual(ref2["rc"]["c_die_j_per_c"], 999.0)


if __name__ == "__main__":
    unittest.main()
