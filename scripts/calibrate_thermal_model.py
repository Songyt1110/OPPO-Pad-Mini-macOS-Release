#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""L0.2 Physical 2nd-Order RC Thermal Model & OPP Power Calibrator for OPD2515.

Fits a 2-node thermal RC network (Silicon Die <-> Chassis Shell <-> Ambient):
    C_die   * dT_die/dt   = P_soc   - (T_die   - T_shell) / R_ds
    C_shell * dT_shell/dt = (T_die  - T_shell) / R_ds - (T_shell - T_amb) / R_sa

Directly from local `capture/android-bench/{balanced,perf}/*/ticks.jsonl` when
available (computing real RMS fit error in °C and stock Android reference targets),
or emits the calibrated anonymized OPD2515 reference model when `capture/` is absent
(so public CI runs deterministically with zero proprietary files).

Zero third-party Python dependencies.
"""
from __future__ import annotations

import argparse
import copy
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# Anonymized calibrated OPD2515 (8.8" tablet, SM8845P) reference parameters
# (aligned with tests/power_thermal_sim_host_test.cpp RcThermalPlant).
REFERENCE_MODEL: dict = {
    "source": "reference_opd2515_calibrated",
    "ambient_c": 26.0,
    "rc": {
        "c_die_j_per_c": 1.20,
        "r_die_shell_c_per_w": 6.64,
        "c_shell_j_per_c": 109.1,
        "r_shell_amb_c_per_w": 2.30,
    },
    "stock_targets": {
        "balanced": {
            "cpu_multi_180s": {"power_avg_mw": 6800.0, "tsens_max_c": 93.0, "shell_max_c": 41.0},
            "gpu_alu_180s":   {"power_avg_mw": 8000.0, "tsens_max_c": 96.0, "shell_max_c": 42.5},
            "dual_burn_210s": {"power_avg_mw": 10500.0, "tsens_max_c": 106.0, "shell_max_c": 44.5},
        },
        "perf": {
            "cpu_multi_180s": {"power_avg_mw": 8500.0, "tsens_max_c": 98.0, "shell_max_c": 43.0},
            "gpu_alu_180s":   {"power_avg_mw": 9200.0, "tsens_max_c": 103.0, "shell_max_c": 44.0},
            "dual_burn_210s": {"power_avg_mw": 12000.0, "tsens_max_c": 109.0, "shell_max_c": 46.0},
        },
    },
}


def load_ticks(ticks_path: Path) -> list[dict]:
    rows: list[dict] = []
    if not ticks_path.is_file():
        return rows
    t0: float | None = None
    for raw in ticks_path.read_text(encoding="utf-8", errors="replace").splitlines():
        raw = raw.strip()
        if not raw:
            continue
        try:
            obj = json.loads(raw)
        except json.JSONDecodeError:
            continue
        ts = obj.get("host_ts")
        if ts is None:
            continue
        if t0 is None:
            t0 = float(ts)
        pwr = (obj.get("power") or {}).get("total_est_mw")
        th = obj.get("thermal") or {}
        die = th.get("tsens_max_c")
        shell = None
        for skey in ("board_ntc_c", "shell_front_c", "battery_tz_c"):
            if th.get(skey) is not None:
                shell = th[skey]
                break
        if pwr is None or die is None or shell is None:
            continue
        cpu = obj.get("cpu") or {}
        gpu = obj.get("gpu") or {}
        rows.append({
            "t": float(ts) - t0,
            "phase": obj.get("phase", "active"),
            "power_w": max(0.2, float(pwr) / 1000.0),
            "die_c": float(die),
            "shell_c": float(shell),
            "perf_mhz": float(cpu.get("perf_cur_mhz") or 0.0),
            "prime_mhz": float(cpu.get("prime_cur_mhz") or 0.0),
            "gpu_mhz": float(gpu.get("gpu_mhz") or 0.0),
        })
    return rows


def simulate_rc_trace(
    rows: list[dict],
    *,
    c_die: float,
    r_ds: float,
    c_shell: float,
    r_sa: float,
    t_amb: float,
) -> tuple[float, float]:
    """Simulate 2-node RC temperatures driven by measured power_w; return (rms_die, rms_shell)."""
    if len(rows) < 2:
        return 0.0, 0.0
    t_die = rows[0]["die_c"]
    t_shell = rows[0]["shell_c"]
    sq_die = 0.0
    sq_shell = 0.0
    n = 0
    for i in range(1, len(rows)):
        dt_total = max(0.05, min(20.0, rows[i]["t"] - rows[i - 1]["t"]))
        p_soc = max(0.1, rows[i - 1]["power_w"] - 1.1)  # subtract ~1.1W display/board baseline
        steps = max(1, int(math.ceil(dt_total / 0.25)))
        dt = dt_total / steps
        for _ in range(steps):
            q_ds = (t_die - t_shell) / r_ds
            q_sa = (t_shell - t_amb) / r_sa
            t_die += ((p_soc - q_ds) / c_die) * dt
            t_shell += ((q_ds - q_sa) / c_shell) * dt
        sq_die += (t_die - rows[i]["die_c"]) ** 2
        sq_shell += (t_shell - rows[i]["shell_c"]) ** 2
        n += 1
    return math.sqrt(sq_die / max(1, n)), math.sqrt(sq_shell / max(1, n))


def fit_from_android_bench(bench_root: Path) -> dict:
    traces: list[tuple[str, list[dict]]] = []
    stock_targets: dict[str, dict[str, dict]] = {}

    for prof in ("balanced", "perf"):
        pdir = bench_root / prof
        if not pdir.is_dir():
            continue
        stock_targets[prof] = {}
        for workload in ("cpu_multi_180s", "gpu_alu_180s", "dual_burn_210s"):
            rows = load_ticks(pdir / workload / "ticks.jsonl")
            if len(rows) >= 5:
                traces.append((f"{prof}/{workload}", rows))
                active = [r for r in rows if r["phase"] == "active"] or rows
                stock_targets[prof][workload] = {
                    "samples": len(active),
                    "power_avg_mw": round(sum(r["power_w"] * 1000.0 for r in active) / len(active), 1),
                    "tsens_max_c": round(max(r["die_c"] for r in active), 2),
                    "tsens_avg_c": round(sum(r["die_c"] for r in active) / len(active), 2),
                    "shell_max_c": round(max(r["shell_c"] for r in active), 2),
                    "perf_avg_mhz": round(sum(r["perf_mhz"] for r in active) / len(active), 1),
                    "prime_avg_mhz": round(sum(r["prime_mhz"] for r in active) / len(active), 1),
                    "gpu_avg_mhz": round(sum(r["gpu_mhz"] for r in active) / len(active), 1),
                }

    if not traces:
        return copy.deepcopy(REFERENCE_MODEL)

    # Coordinate search over bounded physical RC ranges (deterministic, <0.5s, zero deps).
    best = {"c_die": 1.20, "r_ds": 6.64, "c_shell": 109.1, "r_sa": 2.30, "t_amb": 26.0}

    def _loss(p: dict) -> tuple[float, float, float]:
        rd_list, rs_list = [], []
        for _, rows in traces:
            rd, rs = simulate_rc_trace(
                rows,
                c_die=p["c_die"],
                r_ds=p["r_ds"],
                c_shell=p["c_shell"],
                r_sa=p["r_sa"],
                t_amb=p["t_amb"],
            )
            rd_list.append(rd)
            rs_list.append(rs)
        avg_d = sum(rd_list) / len(rd_list)
        avg_s = sum(rs_list) / len(rs_list)
        # Weight shell error 2.5x because shell equilibrium directly governs sustained TDP.
        return avg_d + 2.5 * avg_s, avg_d, avg_s

    best_loss, best_rd, best_rs = _loss(best)
    bounds = {
        "c_die": (0.8, 12.0),
        "r_ds": (2.0, 9.0),
        "c_shell": (60.0, 320.0),
        "r_sa": (0.6, 3.0),
        "t_amb": (22.0, 31.0),
    }
    for scale in (0.35, 0.15, 0.06, 0.02):
        improved = True
        iters = 0
        while improved and iters < 64:
            improved = False
            iters += 1
            for k, (lo, hi) in bounds.items():
                cur = best[k]
                step = max(0.05, cur * scale)
                for cand_val in (max(lo, cur - step), min(hi, cur + step)):
                    cand = dict(best)
                    cand[k] = cand_val
                    loss, rd, rs = _loss(cand)
                    if loss + 1e-4 < best_loss:
                        best = cand
                        best_loss, best_rd, best_rs = loss, rd, rs
                        improved = True

    return {
        "source": "fitted_from_capture_android_bench",
        "traces_used": [name for name, _ in traces],
        "ambient_c": round(best["t_amb"], 2),
        "rc": {
            "c_die_j_per_c": round(best["c_die"], 3),
            "r_die_shell_c_per_w": round(best["r_ds"], 3),
            "c_shell_j_per_c": round(best["c_shell"], 2),
            "r_shell_amb_c_per_w": round(best["r_sa"], 3),
        },
        "fit_rms_c": {
            "die_rms_c": round(best_rd, 2),
            "shell_rms_c": round(best_rs, 2),
        },
        "stock_targets": stock_targets,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--bench-dir", type=Path, default=ROOT / "capture/android-bench")
    ap.add_argument("--out", type=Path, default=ROOT / "out/thermal-calibration/model.json")
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args()

    model = fit_from_android_bench(args.bench_dir)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(model, indent=2) + "\n", encoding="utf-8")

    if args.json:
        print(json.dumps(model, indent=2))
    else:
        rc = model["rc"]
        print(
            f"[calibrate_thermal_model] source={model['source']} "
            f"C_die={rc['c_die_j_per_c']} R_ds={rc['r_die_shell_c_per_w']} "
            f"C_shell={rc['c_shell_j_per_c']} R_sa={rc['r_shell_amb_c_per_w']} "
            f"T_amb={model['ambient_c']}C -> {args.out}"
        )
        if "fit_rms_c" in model:
            print(
                f"  RMS error across {len(model['traces_used'])} traces: "
                f"die={model['fit_rms_c']['die_rms_c']}C, shell={model['fit_rms_c']['shell_rms_c']}C"
            )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
