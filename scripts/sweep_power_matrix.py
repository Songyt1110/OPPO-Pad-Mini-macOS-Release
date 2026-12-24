#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""L2 Zero-Reboot Runtime Power/Thermal Parameter Matrix Sweeper for OPD2515.

Sweeps multiple runtime serial hot-toggle configurations in ONE tablet boot
(no kernel rebuild or reboot between points), enforcing:
  - Strict Thermal Precondition Gate (`tsens_max_c <= cool_tsens_c` and
    `shell_c <= cool_shell_c`) before each point; gate timeout marks point FAIL.
  - Sequential `--step exec:` command dispatch so `[s7] busy` never drops toggles.
  - L-17 compliance: averages `gpu_mhz` strictly over samples with `gpu_gx == 1`
    (never letting IFPC GX=0 power-collapsed zeros corrupt GPU frequency metrics).

Also provides deterministic offline log parsing (`--parse-log`) and `--dry-run`.
Zero third-party Python dependencies.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import os
import re
import statistics
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
try:
    from device_lease import DeviceLease, EXIT_BUSY, LeaseBusyError, LeaseStrengthError
except ImportError:
    DeviceLease = None  # type: ignore[assignment]
    LeaseBusyError = RuntimeError  # type: ignore[assignment]
    LeaseStrengthError = RuntimeError  # type: ignore[assignment]
    EXIT_BUSY = 75

SYS_SNAP_DONE_RX = r"\[sys\] snap\x3a"

DEFAULT_MATRIX: list[dict] = [
    {
        "name": "balanced_ifpc_c4",
        "steps": [
            ("thermal profile balanced", r"\[thermal\]"),
            ("freq gov on", r"\[freq\]"),
            ("gpu dcvs on", r"\[gpu\] dcvs ON"),
            ("gpu ifpc on", r"\[gpu\] ifpc ON"),
            ("pm idle c4", r"\[pm\] idle mode=1"),
        ],
    },
    {
        "name": "perf_ifpc_c4",
        "steps": [
            ("thermal profile perf", r"\[thermal\]"),
            ("freq gov on", r"\[freq\]"),
            ("gpu dcvs on", r"\[gpu\] dcvs ON"),
            ("gpu ifpc on", r"\[gpu\] ifpc ON"),
            ("pm idle c4", r"\[pm\] idle mode=1"),
        ],
    },
    {
        "name": "balanced_no_ifpc",
        "steps": [
            ("thermal profile balanced", r"\[thermal\]"),
            ("freq gov on", r"\[freq\]"),
            ("gpu dcvs on", r"\[gpu\] dcvs ON"),
            ("gpu ifpc off", r"\[gpu\] ifpc OFF"),
            ("pm idle c4", r"\[pm\] idle mode=1"),
        ],
    },
]

RESTORE_STEPS: list[tuple[str, str]] = [
    ("pm idle wfi", r"\[pm\] idle mode=0"),
    ("gpu ifpc off", r"\[gpu\] ifpc OFF"),
    ("gpu dcvs off", r"\[gpu\] dcvs OFF"),
    ("freq gov off", r"\[freq\]"),
    ("thermal gov off", r"\[thermal\]"),
]

_SNAP_KV_RE = re.compile(r"([A-Za-z0-9_]+)=([^\s]+)")


@dataclass
class SnapSample:
    tsens_max_c: float | None = None
    shell_c: float | None = None
    power_mw: float | None = None
    dischg: int | None = None
    chg_susp: int | None = None
    cpu_perf_mhz: float | None = None
    cpu_prime_mhz: float | None = None
    gpu_mhz: float | None = None
    gpu_gx: int | None = None
    smmu_err: int = 0
    raw: str = ""


def parse_sys_snap_line(line: str) -> SnapSample | None:
    """Parse a real `[sys] snap:` telemetry line (Opd2515ThermalPower.cpp format)."""
    if "[sys] snap:" not in line:
        return None
    kv = dict(_SNAP_KV_RE.findall(line))

    def _f(keys: tuple[str, ...]) -> float | None:
        for k in keys:
            val = kv.get(k)
            if not val:
                continue
            m = re.match(r"^(-?\d+(?:\.\d+)?)", val)
            if m:
                return float(m.group(1))
        return None

    def _i(keys: tuple[str, ...]) -> int | None:
        for k in keys:
            val = kv.get(k)
            if not val:
                continue
            m = re.match(r"^(-?\d+)", val)
            if m:
                return int(m.group(1))
        return None

    # Real `sys snap` emits `gpu_ifpc=<0|1>/<pct>%` or `gx=<0|1>` / `gpu_gx=<0|1>`.
    gpu_gx = _i(("gpu_gx", "gx"))
    gpu_mhz = _f(("gpu_mhz",))
    if gpu_gx is None and gpu_mhz is not None:
        gpu_gx = 1 if gpu_mhz > 0 else 0

    return SnapSample(
        tsens_max_c=_f(("tsens_max_c", "tsens", "die_c")),
        shell_c=_f(("shell_c", "board_c", "bat_c")),
        power_mw=_f(("power_mw", "bat_mw", "pwr_mw")),
        dischg=_i(("dischg",)),
        chg_susp=_i(("chg_susp",)),
        cpu_perf_mhz=_f(("cpu_perf_mhz", "perf_mhz")),
        cpu_prime_mhz=_f(("cpu_prime_mhz", "prime_mhz")),
        gpu_mhz=gpu_mhz,
        gpu_gx=gpu_gx,
        smmu_err=_i(("smmu_err",)) or 0,
        raw=line.strip(),
    )


def summarize_samples(name: str, samples: list[SnapSample], *, thermal_gate_met: bool = True) -> dict:
    def _stat(vals: list[float]) -> dict | None:
        if not vals:
            return None
        return {
            "count": len(vals),
            "avg": round(statistics.mean(vals), 2),
            "min": round(min(vals), 2),
            "max": round(max(vals), 2),
            "p95": round(sorted(vals)[int(0.95 * (len(vals) - 1))], 2),
        }

    tsens = [s.tsens_max_c for s in samples if s.tsens_max_c is not None]
    shell = [s.shell_c for s in samples if s.shell_c is not None]
    # Only include active discharge power samples (>0 mW)
    pwr = [
        s.power_mw for s in samples
        if s.power_mw is not None and s.power_mw > 0 and (s.dischg is None or s.dischg == 1)
    ]
    # L-17: exclude IFPC power-collapsed (gpu_gx == 0) zero-MHz samples from GPU MHz average!
    gpu_active = [
        s.gpu_mhz for s in samples
        if s.gpu_mhz is not None and s.gpu_gx == 1
    ]
    gpu_ifpc_zero = sum(1 for s in samples if s.gpu_mhz is not None and s.gpu_gx == 0)
    smmu_errs = sum(s.smmu_err for s in samples)

    return {
        "name": name,
        "sample_count": len(samples),
        "thermal_gate_met": thermal_gate_met,
        "smmu_err_total": smmu_errs,
        "tsens_max_c": _stat(tsens),
        "shell_c": _stat(shell),
        "power_mw": _stat(pwr),
        "gpu_mhz": _stat(gpu_active),
        "gpu_gx0_excluded": gpu_ifpc_zero,
        "ok": len(samples) > 0 and smmu_errs == 0 and thermal_gate_met,
    }


def is_thermally_cooled(sample: SnapSample, *, max_tsens_c: float, max_shell_c: float) -> bool:
    if sample.tsens_max_c is not None and sample.tsens_max_c > max_tsens_c:
        return False
    if sample.shell_c is not None and sample.shell_c > max_shell_c:
        return False
    return sample.tsens_max_c is not None or sample.shell_c is not None


def format_matrix_markdown(results: list[dict], *, cool_tsens_c: float, cool_shell_c: float) -> str:
    lines = [
        "# OPD2515 Zero-Reboot Power/Thermal Matrix Report",
        "",
        f"- Thermal Precondition Gate: `tsens_max_c <= {cool_tsens_c:.1f}°C`, `shell_c <= {cool_shell_c:.1f}°C`",
        "",
        "| Config | Gate | Samples | Power Avg (mW) | TSENS Max (°C) | Shell/Bat Max (°C) | Active GPU Avg (MHz) | SMMU Err | Status |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    for r in results:
        p = r["power_mw"]["avg"] if r.get("power_mw") else None
        t = r["tsens_max_c"]["max"] if r.get("tsens_max_c") else None
        sh = r["shell_c"]["max"] if r.get("shell_c") else None
        g = r["gpu_mhz"]["avg"] if r.get("gpu_mhz") else None
        gate_s = "OK" if r.get("thermal_gate_met", True) else "TIMEOUT"
        lines.append(
            f"| `{r['name']}` | {gate_s} | {r['sample_count']} | "
            f"{f'{p:.1f}' if p is not None else '-'} | "
            f"{f'{t:.1f}' if t is not None else '-'} | "
            f"{f'{sh:.1f}' if sh is not None else '-'} | "
            f"{f'{g:.1f}' if g is not None else '-'} | "
            f"{r['smmu_err_total']} | **{'PASS' if r['ok'] else 'FAIL'}** |"
        )
    return "\n".join(lines) + "\n"


def format_exec_step(cmd: str, done_rx: str, timeout_sec: float) -> str:
    """Format an `exec?:` step for usb_console.py, preventing trailing `:` delimiter collisions."""
    if done_rx.endswith(":"):
        raise ValueError(f"usb_console.py regex must never end with literal ':' (got {done_rx!r}); use '\\x3a'")
    return f"exec?:{cmd}::{done_rx}::{timeout_sec:.0f}"


def _serial_exec_steps(steps: list[tuple[str, str]], *, port: str | None, timeout_per_step: float = 8.0) -> str:
    argv = [sys.executable, str(ROOT / "scripts/usb_console.py"), "--wait", "5", "--tail", "0.3"]
    if port:
        argv.extend(["--port", port])
    for cmd, done_rx in steps:
        argv.extend(["--step", format_exec_step(cmd, done_rx, timeout_per_step)])
    total_timeout = max(20.0, len(steps) * (timeout_per_step + 2.0) + 10.0)
    res = subprocess.run(argv, cwd=str(ROOT), stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=total_timeout)
    if res.returncode != 0:
        raise RuntimeError(f"usb_console.py failed (rc={res.returncode}): {res.stderr.strip()[-300:]}")
    return res.stdout + "\n" + res.stderr


def wait_for_thermal_cooldown(
    *,
    cool_tsens_c: float,
    cool_shell_c: float,
    timeout_sec: float,
    poll_sec: float = 5.0,
    port: str | None = None,
) -> tuple[bool, SnapSample | None]:
    deadline = time.monotonic() + timeout_sec
    last: SnapSample | None = None
    while time.monotonic() < deadline:
        out = _serial_exec_steps([("sys snap", SYS_SNAP_DONE_RX)], port=port, timeout_per_step=6.0)
        for ln in reversed(out.splitlines()):
            s = parse_sys_snap_line(ln)
            if s is not None:
                last = s
                if is_thermally_cooled(s, max_tsens_c=cool_tsens_c, max_shell_c=cool_shell_c):
                    return True, s
                break
        time.sleep(poll_sec)
    return False, last


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--matrix", type=Path, default=None, help="JSON file defining list of {name, steps|commands} points")
    ap.add_argument("--duration", type=float, default=20.0, help="Measurement window seconds per point (default 20)")
    ap.add_argument("--interval", type=float, default=2.0, help="Sampling interval seconds (default 2)")
    ap.add_argument("--cool-tsens-c", type=float, default=38.0, help="Thermal gate max TSENS C before starting point")
    ap.add_argument("--cool-shell-c", type=float, default=34.0, help="Thermal gate max shell/bat C before starting point")
    ap.add_argument("--cool-timeout", type=float, default=180.0, help="Max cooldown wait seconds")
    ap.add_argument("--port", default=None, help="Explicit /dev/cu.usbmodem* path")
    ap.add_argument("--parse-log", type=Path, default=None, help="Offline parse existing serial log containing [sys] snap: lines")
    ap.add_argument("--out-dir", type=Path, default=ROOT / "out/power-matrix")
    ap.add_argument("--no-lease", action="store_true", help="Bypass device_lease.py lock")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args()

    raw_matrix = json.loads(args.matrix.read_text(encoding="utf-8")) if args.matrix else DEFAULT_MATRIX
    matrix: list[dict] = []
    for pt in raw_matrix:
        if "steps" in pt:
            steps = [(s[0], s[1]) for s in pt["steps"]]
        else:
            steps = [(c, r"\[") for c in pt.get("commands", [])]
        matrix.append({"name": pt["name"], "steps": steps})

    if args.parse_log:
        text = args.parse_log.read_text(encoding="utf-8", errors="replace")
        samples = [s for ln in text.splitlines() if (s := parse_sys_snap_line(ln)) is not None]
        res = [summarize_samples(args.parse_log.stem, samples)]
        md = format_matrix_markdown(res, cool_tsens_c=args.cool_tsens_c, cool_shell_c=args.cool_shell_c)
        if args.json:
            print(json.dumps(res, indent=2))
        else:
            print(md)
        return 0 if res[0]["ok"] else 4

    if args.dry_run:
        payload = {
            "dry_run": True,
            "cool_tsens_c": args.cool_tsens_c,
            "cool_shell_c": args.cool_shell_c,
            "duration_s": args.duration,
            "points": [{"name": p["name"], "commands": [s[0] for s in p["steps"]]} for p in matrix],
            "restore": [s[0] for s in RESTORE_STEPS],
        }
        if args.json:
            print(json.dumps(payload, indent=2))
        else:
            print(f"=== sweep_power_matrix.py DRY-RUN ({len(matrix)} points) ===")
            print(f"  Thermal gate: tsens <= {args.cool_tsens_c:.1f} C, shell <= {args.cool_shell_c:.1f} C")
            for idx, pt in enumerate(matrix, 1):
                print(f"  [{idx}] {pt['name']}: {' ; '.join(s[0] for s in pt['steps'])}")
        return 0

    lease_ctx = None
    if DeviceLease is not None and not args.no_lease and os.environ.get("OPD_LEASE_BYPASS") != "1":
        est_ttl = max(300.0, len(matrix) * (args.duration + args.cool_timeout + 30.0))
        lease_ctx = DeviceLease(
            mode="exclusive-ui",
            owner=os.environ.get("OPD_LEASE_OWNER") or "sweep_power_matrix",
            wait_sec=180.0,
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

    args.out_dir.mkdir(parents=True, exist_ok=True)
    results: list[dict] = []
    try:
        for pt in matrix:
            cooled, snap = wait_for_thermal_cooldown(
                cool_tsens_c=args.cool_tsens_c,
                cool_shell_c=args.cool_shell_c,
                timeout_sec=args.cool_timeout,
                port=args.port,
            )
            samples: list[SnapSample] = []
            if cooled:
                _serial_exec_steps(pt["steps"], port=args.port)
                end = time.monotonic() + args.duration
                while time.monotonic() < end:
                    out = _serial_exec_steps([("sys snap", SYS_SNAP_DONE_RX)], port=args.port, timeout_per_step=6.0)
                    for ln in out.splitlines():
                        s = parse_sys_snap_line(ln)
                        if s is not None:
                            samples.append(s)
                    rem = end - time.monotonic()
                    if rem > 0:
                        time.sleep(min(args.interval, rem))
            summary = summarize_samples(pt["name"], samples, thermal_gate_met=cooled)
            summary["pre_tsens_c"] = snap.tsens_max_c if snap else None
            results.append(summary)
    finally:
        try:
            _serial_exec_steps(RESTORE_STEPS, port=args.port)
        except Exception:
            pass
        if lease_ctx is not None:
            lease_ctx.__exit__(None, None, None)

    md = format_matrix_markdown(results, cool_tsens_c=args.cool_tsens_c, cool_shell_c=args.cool_shell_c)
    (args.out_dir / "matrix-report.md").write_text(md, encoding="utf-8")
    (args.out_dir / "matrix-report.json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    if args.json:
        print(json.dumps(results, indent=2))
    else:
        print(md)
    return 0 if all(r["ok"] for r in results) else 4


if __name__ == "__main__":
    raise SystemExit(main())
