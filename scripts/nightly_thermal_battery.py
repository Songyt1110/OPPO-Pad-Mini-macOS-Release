#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""L4 Overnight Unattended Battery, Deep-Sleep, & Stock-Android Thermal/Perf Runner.

Automates long-running physical verification on OPD2515 without human supervision:
  1. Pure-battery deep-sleep stress loop (using software `chg_suspend` so USB-C
     stays plugged in while measuring true battery net discharge mW, then
     `chg_resume` between cycles to maintain 60-85% SoC):
       - Runs N cycles sequentially via `usb_console.py --step` (`exec:s6 pm sleep <dur> chg`
         waiting for `[pm] sleep WAKE OK`, then `fb hash`, `lpm stats`, `lpm idle`, `sys snap`)
         so serial RX never breaks `usbcon_set_quiet()` or triggers `[s7] busy` drops.
       - Extracts real `sleep_mw=` directly from `[pm] sleep WAKE OK ... sleep_mw=<N>`.
  2. Idle lit Stage 7 capture via `scripts/bench_stage7.sh --capture` (reading nested
     `bench_data["metrics"]` cleanly and failing explicitly on capture failure).
  3. Alignment table against `capture/android-bench/` (when present) or calibrated reference
     targets, plus automatic E2 RCA escalation (`lpm stats` + `lpm idle` + `sys snap`)
     whenever any Stage 7 guardrail or baseline delta is breached.

Also supports `--offline-report` and `--dry-run`. Zero third-party Python dependencies.
"""
from __future__ import annotations

import argparse
import datetime
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import calibrate_thermal_model as cal_mod
import sweep_power_matrix as sweep_mod
try:
    from device_lease import DeviceLease, EXIT_BUSY, LeaseBusyError, LeaseStrengthError
except ImportError:
    DeviceLease = None  # type: ignore[assignment]
    LeaseBusyError = RuntimeError  # type: ignore[assignment]
    LeaseStrengthError = RuntimeError  # type: ignore[assignment]
    EXIT_BUSY = 75

SYS_SNAP_DONE_RX = r"\[sys\] snap\x3a"
LPM_STATS_DONE_RX = r"\[lpm\] ddr_stats"
LPM_IDLE_DONE_RX = r"\[lpm\] cnts\x3a"

DEFAULT_THRESHOLDS = {
    "max_idle_mw": 4000.0,
    "max_sleep_mw": 800.0,
    "max_idle_regression_mw": 150.0,
    "max_sleep_regression_mw": 150.0,
    "max_tsens_c": 95.0,
    "max_fps_p99_ms": 8.33,
}


def parse_lpm_stats(text: str) -> dict:
    """Extract RPMh aosd/cxsd/ddr counts and PSCI C4/CL5/SS3 counts from serial text."""
    rpmh: dict[str, dict] = {}
    for m in re.finditer(r"stat\s+'([^']+)':\s+cnt=(\d+)\s+accum=(\d+)ms", text):
        rpmh[m.group(1).strip()] = {"cnt": int(m.group(2)), "accum_ms": int(m.group(3))}

    psci: dict[str, int] = {}
    for m in re.finditer(r"\b(wfi|c4|cl5|ss3)=(\d+)\((\d+)%\)", text):
        psci[m.group(1)] = int(m.group(2))
        psci[f"{m.group(1)}_pct"] = int(m.group(3))

    return {"rpmh": rpmh, "psci": psci}


def parse_sleep_wake_line(text: str, expected_dur: int | None = None) -> dict:
    """Parse `[pm] sleep WAKE OK dur=<N>s sleep_mw=<M> ...` emitted by Opd2515ThermalPower.cpp."""
    dur_pat = str(expected_dur) if expected_dur is not None else r"\d+"
    m = re.search(rf"\[pm\] sleep WAKE OK dur=({dur_pat})s([^\r\n]*)", text)
    if not m:
        return {"woke": False, "dur_s": None, "sleep_mw": None}
    tail = m.group(2)
    m_mw = re.search(r"\bsleep_mw=(\d+(?:\.\d+)?)", tail)
    return {
        "woke": True,
        "dur_s": int(m.group(1)),
        "sleep_mw": float(m_mw.group(1)) if m_mw else None,
    }


def extract_bench_stage7_metrics(bench_json: dict) -> dict:
    """Extract Stage 7 metrics supporting both nested `{"metrics": {...}}` and flat dicts."""
    if not isinstance(bench_json, dict):
        return {}
    metrics = bench_json.get("metrics")
    if isinstance(metrics, dict):
        return metrics
    return bench_json


def evaluate_regressions(
    current: dict,
    *,
    baseline: dict | None = None,
    thresholds: dict | None = None,
    require_metrics: bool = False,
) -> dict:
    """Evaluate Stage 7 guardrails & deltas; determine whether automatic E2 escalation is required."""
    thr = dict(DEFAULT_THRESHOLDS)
    if thresholds:
        thr.update(thresholds)

    reasons: list[str] = []

    idle_mw = current.get("power_idle_mw")
    sleep_mw = current.get("sleep_mw")
    tsens_max = current.get("tsens_max_c")
    fps_p99 = current.get("fps_p99_ms")
    smmu_err = int(current.get("smmu_err") or 0)
    sleep_wake_fails = int(current.get("sleep_wake_fails") or 0)
    bench_rc = current.get("bench_rc")

    if bench_rc is not None and int(bench_rc) != 0:
        reasons.append(f"bench_stage7 failed (rc={bench_rc})")
    if require_metrics and idle_mw is None and sleep_mw is None:
        reasons.append("missing required power telemetry (power_idle_mw and sleep_mw both None)")
    if smmu_err > 0:
        reasons.append(f"smmu_err={smmu_err} > 0")
    if sleep_wake_fails > 0:
        reasons.append(f"sleep_wake_fails={sleep_wake_fails} > 0")
    if idle_mw is not None and idle_mw > thr["max_idle_mw"]:
        reasons.append(f"power_idle_mw={idle_mw:.1f} > {thr['max_idle_mw']:.1f}")
    if sleep_mw is not None and sleep_mw > thr["max_sleep_mw"]:
        reasons.append(f"sleep_mw={sleep_mw:.1f} > {thr['max_sleep_mw']:.1f}")
    if tsens_max is not None and tsens_max >= thr["max_tsens_c"]:
        reasons.append(f"tsens_max_c={tsens_max:.1f} >= {thr['max_tsens_c']:.1f}")
    if fps_p99 is not None and fps_p99 > thr["max_fps_p99_ms"]:
        reasons.append(f"fps_p99_ms={fps_p99:.2f} > {thr['max_fps_p99_ms']:.2f}")

    if baseline:
        b_metrics = extract_bench_stage7_metrics(baseline)
        b_idle = b_metrics.get("power_idle_mw")
        if idle_mw is not None and b_idle is not None and (idle_mw - b_idle) > thr["max_idle_regression_mw"]:
            reasons.append(f"idle_delta=+{idle_mw - b_idle:.1f}mW > +{thr['max_idle_regression_mw']:.1f}mW")
        b_sleep = b_metrics.get("sleep_mw")
        if sleep_mw is not None and b_sleep is not None and (sleep_mw - b_sleep) > thr["max_sleep_regression_mw"]:
            reasons.append(f"sleep_delta=+{sleep_mw - b_sleep:.1f}mW > +{thr['max_sleep_regression_mw']:.1f}mW")

    return {
        "ok": len(reasons) == 0,
        "escalate_e2": len(reasons) > 0,
        "reasons": reasons,
    }


def build_alignment_table(current: dict, stock_model: dict) -> list[dict]:
    """Compare measured macOS metrics against stock ColorOS Android Balanced/Perf targets."""
    rows: list[dict] = []
    stock_bal = (stock_model.get("stock_targets") or {}).get("balanced") or {}
    stock_perf = (stock_model.get("stock_targets") or {}).get("perf") or {}
    workloads = current.get("workloads") or {}

    for wl in ("cpu_multi_180s", "gpu_alu_180s", "dual_burn_210s"):
        cur = workloads.get(wl) or {}
        sb = stock_bal.get(wl) or {}
        sp = stock_perf.get(wl) or {}
        rows.append({
            "workload": wl,
            "macos_power_mw": cur.get("power_avg_mw"),
            "android_bal_power_mw": sb.get("power_avg_mw"),
            "android_perf_power_mw": sp.get("power_avg_mw"),
            "macos_tsens_max_c": cur.get("tsens_max_c"),
            "android_bal_tsens_max_c": sb.get("tsens_max_c"),
            "macos_shell_max_c": cur.get("shell_max_c"),
            "android_bal_shell_max_c": sb.get("shell_max_c"),
        })
    return rows


def render_nightly_markdown(
    *,
    tag: str,
    current: dict,
    verdict: dict,
    alignment: list[dict],
    e2_evidence: dict | None = None,
) -> str:
    def _fmt(v, unit: str = "") -> str:
        if v is None:
            return "-"
        if isinstance(v, float):
            return f"{v:.1f}{unit}"
        return f"{v}{unit}"

    lines = [
        f"# OPD2515 L4 Nightly Thermal, Battery & Deep-Sleep Report (`{tag}`)",
        "",
        f"- Overall: **{'PASS' if verdict['ok'] else 'FAIL'}**",
        f"- Auto E2 Escalation Triggered: `{verdict['escalate_e2']}`",
        f"- Idle Power: `{_fmt(current.get('power_idle_mw'), ' mW')}` | Sleep Power: `{_fmt(current.get('sleep_mw'), ' mW')}`",
        f"- Peak TSENS: `{_fmt(current.get('tsens_max_c'), ' °C')}` | FPS P99: `{_fmt(current.get('fps_p99_ms'), ' ms')}` | SMMU Errors: `{current.get('smmu_err', 0)}`",
        f"- Sleep/Wake Cycles: `{current.get('sleep_wake_passed', 0)}/{current.get('sleep_wake_total', 0)}` passed",
    ]
    if verdict["reasons"]:
        lines.extend(["", "## Guardrail Breaches", ""])
        for r in verdict["reasons"]:
            lines.append(f"- `{r}`")

    lines.extend([
        "",
        "## macOS vs Stock ColorOS Android Alignment",
        "",
        "| Workload | macOS Avg Power | Android Bal Power | Android Perf Power | macOS Max Die | Android Bal Die | macOS Max Shell | Android Bal Shell |",
        "|---|---|---|---|---|---|---|---|",
    ])
    for row in alignment:
        lines.append(
            f"| `{row['workload']}` | {_fmt(row['macos_power_mw'], ' mW')} | {_fmt(row['android_bal_power_mw'], ' mW')} | "
            f"{_fmt(row['android_perf_power_mw'], ' mW')} | {_fmt(row['macos_tsens_max_c'], ' °C')} | "
            f"{_fmt(row['android_bal_tsens_max_c'], ' °C')} | {_fmt(row['macos_shell_max_c'], ' °C')} | "
            f"{_fmt(row['android_bal_shell_max_c'], ' °C')} |"
        )

    if e2_evidence:
        lines.extend(["", "## Automatic E2 Escalation Capture", ""])
        for k, v in e2_evidence.items():
            lines.append(f"- `{k}`: `{v}`")

    return "\n".join(lines) + "\n"


def build_sleep_cycle_steps(sleep_dur: int) -> list[tuple[str, str, int]]:
    return [
        (f"s6 pm sleep {sleep_dur} chg", rf"\[pm\] sleep WAKE OK dur={sleep_dur}s", sleep_dur + 30),
        ("fb hash", r"\[fb-hash\]", 8),
        ("lpm stats", LPM_STATS_DONE_RX, 8),
        ("lpm idle", LPM_IDLE_DONE_RX, 8),
        ("sys snap", SYS_SNAP_DONE_RX, 8),
    ]


def build_e2_escalation_steps() -> list[tuple[str, str, int]]:
    return [
        ("lpm stats", LPM_STATS_DONE_RX, 8),
        ("lpm idle", LPM_IDLE_DONE_RX, 8),
        ("sys snap", SYS_SNAP_DONE_RX, 8),
    ]


def _serial_exec_steps(steps: list[tuple[str, str, int]], *, port: str | None) -> str:
    argv = [sys.executable, str(ROOT / "scripts/usb_console.py"), "--wait", "5", "--tail", "0.5"]
    if port:
        argv.extend(["--port", port])
    total_timeout = 15.0
    for cmd, done_rx, tsec in steps:
        argv.extend(["--step", sweep_mod.format_exec_step(cmd, done_rx, float(tsec))])
        total_timeout += tsec + 3.0
    r = subprocess.run(argv, cwd=str(ROOT), stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=total_timeout)
    if r.returncode != 0:
        raise RuntimeError(f"usb_console.py failed (rc={r.returncode}): {r.stderr.strip()[-300:]}")
    return r.stdout + "\n" + r.stderr


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--tag", default=datetime.datetime.now().strftime("nightly-%Y%m%d-%H%M%S"))
    ap.add_argument("--sleep-cycles", type=int, default=10, help="Number of chg_suspend deep-sleep cycles (default 10)")
    ap.add_argument("--sleep-dur", type=int, default=20, help="Seconds per deep-sleep cycle (15..60; default 20)")
    ap.add_argument("--cool-tsens-c", type=float, default=38.0)
    ap.add_argument("--cool-shell-c", type=float, default=34.0)
    ap.add_argument("--baseline", type=Path, default=None, help="Optional previous nightly/bench_stage7 JSON baseline")
    ap.add_argument("--offline-report", type=Path, default=None, help="Evaluate an existing JSON metrics file offline")
    ap.add_argument("--bench-dir", type=Path, default=ROOT / "capture/android-bench")
    ap.add_argument("--out-dir", type=Path, default=ROOT / "out/nightly")
    ap.add_argument("--port", default=None)
    ap.add_argument("--no-lease", action="store_true", help="Bypass device_lease.py lock")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args()

    if args.sleep_cycles < 0:
        ap.error("--sleep-cycles must be >= 0")
    if args.sleep_cycles > 0 and (args.sleep_dur < 15 or args.sleep_dur > 60):
        ap.error("--sleep-dur must be between 15 and 60 seconds (chg_suspend requires >=15s, kernel clamps <=60s)")

    stock_model = cal_mod.fit_from_android_bench(args.bench_dir)
    baseline_data = json.loads(args.baseline.read_text(encoding="utf-8")) if (args.baseline and args.baseline.is_file()) else None

    if args.offline_report:
        current = json.loads(args.offline_report.read_text(encoding="utf-8"))
        verdict = evaluate_regressions(current, baseline=baseline_data)
        alignment = build_alignment_table(current, stock_model)
        md = render_nightly_markdown(tag=args.tag, current=current, verdict=verdict, alignment=alignment)
        args.out_dir.mkdir(parents=True, exist_ok=True)
        (args.out_dir / "NIGHTLY_REPORT.md").write_text(md, encoding="utf-8")
        out_payload = {"tag": args.tag, "verdict": verdict, "current": current, "alignment": alignment}
        (args.out_dir / "nightly.json").write_text(json.dumps(out_payload, indent=2) + "\n", encoding="utf-8")
        if args.json:
            print(json.dumps(out_payload, indent=2))
        else:
            print(md)
        return 0 if verdict["ok"] else 4

    if args.dry_run:
        plan = {
            "dry_run": True,
            "tag": args.tag,
            "sleep_cycles": args.sleep_cycles,
            "sleep_dur_s": args.sleep_dur,
            "thermal_gate": {"tsens_max_c": args.cool_tsens_c, "shell_c": args.cool_shell_c},
            "stock_model_source": stock_model["source"],
            "stages": [
                f"1) Deep-sleep loop: {args.sleep_cycles}x sequential exec `s6 pm sleep {args.sleep_dur} chg` -> `fb hash` -> `lpm stats` -> `lpm idle` -> `sys snap`",
                "2) Idle lit Stage 7 capture via `scripts/bench_stage7.sh --capture`",
                "3) Regression evaluation against Stage 7 guardrails & stock ColorOS Android baseline table",
                "4) Automatic E2 escalation (`lpm stats` + `lpm idle` + `sys snap`) if regression detected",
            ],
        }
        if args.json:
            print(json.dumps(plan, indent=2))
        else:
            print(f"=== nightly_thermal_battery.py DRY-RUN ({args.tag}) ===")
            for s in plan["stages"]:
                print(f"  {s}")
        return 0

    # Live execution on tablet (guarded by outer exclusive-boot lease across the full run)
    lease_ctx = None
    if DeviceLease is not None and not args.no_lease and os.environ.get("OPD_LEASE_BYPASS") != "1":
        est_ttl = max(300.0, args.sleep_cycles * (args.sleep_dur + 45.0) + 180.0)
        lease_ctx = DeviceLease(
            mode="exclusive-boot",
            owner=os.environ.get("OPD_LEASE_OWNER") or f"nightly:{args.tag}",
            wait_sec=300.0,
            ttl_sec=est_ttl,
        )
        try:
            lease_ctx.__enter__()
        except LeaseBusyError as exc:
            print(str(exc), file=sys.stderr, flush=True)
            return EXIT_BUSY
        except LeaseStrengthError as exc:
            print(f"ERROR: {exc}", file=sys.stderr, flush=True)
            return 2

    try:
        args.out_dir.mkdir(parents=True, exist_ok=True)
        sleep_passed = 0
        sleep_fails = 0
        smmu_errs = 0
        sleep_mws: list[float] = []
        tsens_vals: list[float] = []
        lpm_log = ""

        for _ in range(args.sleep_cycles):
            out = _serial_exec_steps(build_sleep_cycle_steps(args.sleep_dur), port=args.port)
            lpm_log = out
            sw = parse_sleep_wake_line(out, expected_dur=args.sleep_dur)
            fb_ok = "[fb-hash]" in out
            snap = None
            for ln in reversed(out.splitlines()):
                s = sweep_mod.parse_sys_snap_line(ln)
                if s:
                    snap = s
                    break
            if snap:
                smmu_errs += snap.smmu_err
                if snap.tsens_max_c is not None:
                    tsens_vals.append(snap.tsens_max_c)
            if sw["sleep_mw"] is not None:
                sleep_mws.append(sw["sleep_mw"])
            if sw["woke"] and fb_ok and (snap is None or snap.smmu_err == 0):
                sleep_passed += 1
            else:
                sleep_fails += 1
            _serial_exec_steps([("s6 pm chg_resume", r"\[bat\]", 6)], port=args.port)
            time.sleep(3.0)

        bench_cmd = [
            "bash", str(ROOT / "scripts/bench_stage7.sh"),
            "--capture", args.tag, "--duration", "30", "--out-dir", str(args.out_dir),
        ]
        if args.port:
            bench_cmd.extend(["--port", args.port])
        bench_rc = subprocess.run(
            bench_cmd,
            cwd=str(ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        ).returncode
        bench_json_p = args.out_dir / f"{args.tag}.json"
        bench_raw = json.loads(bench_json_p.read_text(encoding="utf-8")) if (bench_rc == 0 and bench_json_p.is_file()) else {}
        bm = extract_bench_stage7_metrics(bench_raw)

        tsens_candidates = list(tsens_vals)
        if bm.get("tsens_max_c") is not None:
            tsens_candidates.append(float(bm["tsens_max_c"]))

        current = {
            "bench_rc": bench_rc,
            "power_idle_mw": bm.get("power_idle_mw"),
            "sleep_mw": round(sum(sleep_mws) / len(sleep_mws), 1) if sleep_mws else bm.get("sleep_mw"),
            "tsens_max_c": max(tsens_candidates) if tsens_candidates else None,
            "fps_p99_ms": bm.get("fps_p99_ms"),
            "smmu_err": smmu_errs,
            "sleep_wake_passed": sleep_passed,
            "sleep_wake_fails": sleep_fails,
            "sleep_wake_total": args.sleep_cycles,
            "lpm": parse_lpm_stats(lpm_log),
            "workloads": {},
        }

        verdict = evaluate_regressions(current, baseline=baseline_data, require_metrics=True)
        e2_evidence: dict | None = None
        if verdict["escalate_e2"]:
            lpm_extra = _serial_exec_steps(build_e2_escalation_steps(), port=args.port)
            (args.out_dir / "e2-lpm.log").write_text(lpm_extra, encoding="utf-8")
            e2_evidence = {
                "lpm_dump": str(args.out_dir / "e2-lpm.log"),
                "rpmh_stats": parse_lpm_stats(lpm_extra)["rpmh"],
            }

        alignment = build_alignment_table(current, stock_model)
        md = render_nightly_markdown(tag=args.tag, current=current, verdict=verdict, alignment=alignment, e2_evidence=e2_evidence)
        (args.out_dir / "NIGHTLY_REPORT.md").write_text(md, encoding="utf-8")
        out_payload = {"tag": args.tag, "verdict": verdict, "current": current, "alignment": alignment, "e2": e2_evidence}
        (args.out_dir / "nightly.json").write_text(json.dumps(out_payload, indent=2) + "\n", encoding="utf-8")
        if args.json:
            print(json.dumps(out_payload, indent=2))
        else:
            print(md)
        return 0 if verdict["ok"] else 4
    finally:
        if lease_ctx is not None:
            lease_ctx.__exit__(None, None, None)


if __name__ == "__main__":
    raise SystemExit(main())
