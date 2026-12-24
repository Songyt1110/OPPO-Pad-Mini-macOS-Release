#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""L0 Read-Only Hardware Spec Cross-Checker against Local OPD2515 DTS / OPPO SM8845P Repos.

Performs two tiers of deterministic, zero-dependency, read-only audits:
  1. Always-on (public CI & local): verifies that L0 simulator hardware tables
     (`tests/power_thermal_sim_host_test.cpp::kGpuOppsMhz`) match production driver
     tables (`board/opd2515/package/Opd2515GpuProbe.cpp::kAlorGpuOpps`) bit-for-bit.
  2. Optional local groundtruth (skipped cleanly when gitignored `capture/` is absent,
     unless `--require-live-dts` or `--require-oppo-kernel` is passed):
     - Cross-checks `capture/live.dts` (`qcom,gpu-freq`) against production & L0 tables.
     - Inspects local `capture/oppo-kernel/` clones of OPPO's official SM8845P open-source
       kernel repos (`oppo/sm8845_b_16.0_pad_mini`, see `docs/DEV_WORKFLOW.md` §5.1) and
       cross-checks GPU OPP DTS specifications when present.

Strictly read-only: NEVER writes to or imports GPL code into this repository.
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
WORKSPACE_ROOT = ROOT.parent

OPPO_KERNEL_REPOS: tuple[str, ...] = (
    "android_kernel_common_oppo_sm8845",
    "android_kernel_oppo_sm8845",
    "android_kernel_modules_and_devicetree_oppo_sm8845",
)

RE_GPU_PROBE_OPP_BLOCK = re.compile(
    r"kAlorGpuOpps\s*\[\s*\]\s*=\s*\{(?P<body>[^;]+?)\};",
    re.DOTALL,
)
RE_GPU_PROBE_ROW = re.compile(r"\{\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*,\s*0x[0-9a-fA-F]+u?\s*\}")

RE_SIM_GPU_OPP_BLOCK = re.compile(
    r"kGpuOppsMhz\s*\[\s*\]\s*=\s*\{(?P<body>[^;]+?)\};",
    re.DOTALL,
)
RE_UINT_LITERAL = re.compile(r"\b(\d+)u?\b")
RE_DTS_GPU_FREQ = re.compile(r"qcom,gpu-freq\s*=\s*<\s*(0x[0-9a-fA-F]+|\d+)\s*>")


def _main_checkout_root() -> Path | None:
    try:
        raw = subprocess.check_output(
            ["git", "-C", str(ROOT), "rev-parse", "--git-common-dir"],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=5,
        ).strip()
    except Exception:
        return None
    if not raw:
        return None
    p = Path(raw)
    if not p.is_absolute():
        p = (ROOT / p).resolve()
    else:
        p = p.resolve()
    return p.parent if p.is_dir() else None


def find_capture_dir(explicit: Path | None = None) -> Path | None:
    if explicit is not None:
        return explicit if explicit.is_dir() else None
    cands = [ROOT / "capture", WORKSPACE_ROOT / "capture"]
    main_root = _main_checkout_root()
    if main_root is not None and main_root != ROOT:
        cands.append(main_root / "capture")
    for cand in cands:
        if cand.is_dir():
            return cand
    return None


def parse_prod_gpu_opps_mhz(gpu_probe_path: Path) -> list[int]:
    text = gpu_probe_path.read_text(encoding="utf-8", errors="replace")
    m = RE_GPU_PROBE_OPP_BLOCK.search(text)
    if not m:
        raise ValueError(f"kAlorGpuOpps[] not found in {gpu_probe_path}")
    freqs = [int(row.group(1)) for row in RE_GPU_PROBE_ROW.finditer(m.group("body"))]
    if not freqs:
        raise ValueError(f"No GPU OPP rows parsed from {gpu_probe_path}")
    return freqs


def parse_sim_gpu_opps_mhz(sim_test_path: Path) -> list[int]:
    text = sim_test_path.read_text(encoding="utf-8", errors="replace")
    m = RE_SIM_GPU_OPP_BLOCK.search(text)
    if not m:
        raise ValueError(f"kGpuOppsMhz[] not found in {sim_test_path}")
    vals = [int(tok.group(1)) for tok in RE_UINT_LITERAL.finditer(m.group("body"))]
    # Index 0 is the 1-based sentinel 0u
    if vals and vals[0] == 0:
        vals = vals[1:]
    if not vals:
        raise ValueError(f"No GPU OPP values parsed from {sim_test_path}")
    return vals


def parse_dts_gpu_freqs_mhz(dts_text: str) -> list[int]:
    """Extract sorted unique GPU OPP frequencies (MHz) from `qcom,gpu-freq = <...>` properties."""
    freqs: set[int] = set()
    for m in RE_DTS_GPU_FREQ.finditer(dts_text):
        hz = int(m.group(1), 0)
        mhz = hz // 1_000_000
        if mhz > 0:
            freqs.add(mhz)
    return sorted(freqs)


def inspect_oppo_kernel_dir(
    oppo_dir: Path | None,
    expected_gpu_opps_mhz: list[int],
) -> dict:
    if oppo_dir is None or not oppo_dir.is_dir():
        return {
            "status": "SKIP",
            "present": False,
            "path": str(oppo_dir) if oppo_dir else None,
            "repos": {},
            "dts_gpu_opp_match": None,
            "detail": "capture/oppo-kernel/ not cloned locally (optional; see docs/DEV_WORKFLOW.md §5.1)",
        }

    repo_status: dict[str, bool] = {}
    for name in OPPO_KERNEL_REPOS:
        repo_status[name] = (oppo_dir / name).is_dir()

    mod_repo = oppo_dir / "android_kernel_modules_and_devicetree_oppo_sm8845"
    matched_dts: list[str] = []
    candidate_tables: list[dict] = []
    if mod_repo.is_dir():
        for dts_file in sorted(mod_repo.rglob("*.dts*")):
            if not dts_file.is_file():
                continue
            try:
                raw = dts_file.read_text(encoding="utf-8", errors="replace")
            except OSError:
                continue
            if "qcom,gpu-freq" not in raw:
                continue
            freqs = parse_dts_gpu_freqs_mhz(raw)
            if not freqs:
                continue
            rel = dts_file.relative_to(mod_repo).as_posix()
            if freqs == expected_gpu_opps_mhz:
                matched_dts.append(rel)
            elif len(freqs) >= 10:
                candidate_tables.append({"file": rel, "count": len(freqs), "min_mhz": freqs[0], "max_mhz": freqs[-1]})

    all_present = all(repo_status.values())
    if matched_dts:
        status = "PASS"
        detail = f"Matched {len(expected_gpu_opps_mhz)}-level Adreno 829 GPU OPP table in {matched_dts[0]}"
        dts_match: bool | None = True
    elif not mod_repo.is_dir():
        status = "WARN"
        detail = "oppo-kernel/ exists but android_kernel_modules_and_devicetree_oppo_sm8845 is missing"
        dts_match = None
    elif candidate_tables:
        status = "WARN"
        detail = (
            f"Found {len(candidate_tables)} GPU OPP DTS file(s) in oppo-kernel, none identical to "
            f"17-level OPD2515 table (multi-SoC/binning DTS overlays may need board-specific selection)"
        )
        dts_match = False
    else:
        status = "PASS" if all_present else "WARN"
        detail = "oppo-kernel/ present; no standalone qcom,gpu-freq DTS table matched"
        dts_match = None

    return {
        "status": status,
        "present": True,
        "path": str(oppo_dir),
        "repos": repo_status,
        "matched_dts": matched_dts,
        "candidate_tables": candidate_tables[:5],
        "dts_gpu_opp_match": dts_match,
        "detail": detail,
    }


def run_audit(
    *,
    root: Path = ROOT,
    capture_dir: Path | None = None,
    oppo_kernel_dir: Path | None = None,
    require_live_dts: bool = False,
    require_oppo_kernel: bool = False,
) -> dict:
    gpu_probe = root / "board/opd2515/package/Opd2515GpuProbe.cpp"
    sim_test = root / "tests/power_thermal_sim_host_test.cpp"

    prod_opps = parse_prod_gpu_opps_mhz(gpu_probe)
    sim_opps = parse_sim_gpu_opps_mhz(sim_test)
    prod_vs_sim_ok = prod_opps == sim_opps

    errors: list[str] = []
    if not prod_vs_sim_ok:
        errors.append(
            f"GPU OPP drift: Opd2515GpuProbe.cpp ({prod_opps}) != power_thermal_sim_host_test.cpp ({sim_opps})"
        )

    cap = find_capture_dir(capture_dir)
    live_dts_path = (cap / "live.dts") if cap is not None else None
    live_dts_result: dict
    if live_dts_path is not None and live_dts_path.is_file():
        dts_opps = parse_dts_gpu_freqs_mhz(live_dts_path.read_text(encoding="utf-8", errors="replace"))
        ok_live = dts_opps == prod_opps
        live_dts_result = {
            "status": "PASS" if ok_live else "FAIL",
            "present": True,
            "path": str(live_dts_path),
            "gpu_opps_mhz": dts_opps,
        }
        if not ok_live:
            errors.append(f"live.dts GPU OPP mismatch: live.dts={dts_opps} vs prod={prod_opps}")
    else:
        live_dts_result = {
            "status": "FAIL" if require_live_dts else "SKIP",
            "present": False,
            "path": str(live_dts_path) if live_dts_path else None,
        }
        if require_live_dts:
            errors.append("Required local capture/live.dts not found")

    resolved_oppo = oppo_kernel_dir if oppo_kernel_dir is not None else ((cap / "oppo-kernel") if cap else None)
    oppo_result = inspect_oppo_kernel_dir(resolved_oppo, prod_opps)
    if require_oppo_kernel and not oppo_result["present"]:
        oppo_result["status"] = "FAIL"
        errors.append("Required local capture/oppo-kernel/ not found (see docs/DEV_WORKFLOW.md §5.1)")

    return {
        "ok": len(errors) == 0,
        "prod_gpu_opps_mhz": prod_opps,
        "sim_gpu_opps_mhz": sim_opps,
        "prod_vs_sim_match": prod_vs_sim_ok,
        "live_dts": live_dts_result,
        "oppo_kernel": oppo_result,
        "errors": errors,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--capture-dir", type=Path, default=None, help="Override local gitignored capture/ directory")
    ap.add_argument("--oppo-kernel-dir", type=Path, default=None, help="Override local capture/oppo-kernel/ directory")
    ap.add_argument("--require-live-dts", action="store_true", help="Fail if capture/live.dts is absent")
    ap.add_argument("--require-oppo-kernel", action="store_true", help="Fail if capture/oppo-kernel/ is absent")
    ap.add_argument("--json", dest="as_json", action="store_true", help="Emit JSON report")
    args = ap.parse_args()

    res = run_audit(
        capture_dir=args.capture_dir,
        oppo_kernel_dir=args.oppo_kernel_dir,
        require_live_dts=args.require_live_dts,
        require_oppo_kernel=args.require_oppo_kernel,
    )

    if args.as_json:
        print(json.dumps(res, indent=2, ensure_ascii=False))
    else:
        print(
            f"[dts-audit] prod_vs_sim={'PASS' if res['prod_vs_sim_match'] else 'FAIL'} "
            f"({len(res['prod_gpu_opps_mhz'])} GPU OPPs: "
            f"{res['prod_gpu_opps_mhz'][0]}..{res['prod_gpu_opps_mhz'][-1]} MHz)"
        )
        print(f"[dts-audit] live_dts={res['live_dts']['status']}")
        print(f"[dts-audit] oppo_kernel={res['oppo_kernel']['status']} ({res['oppo_kernel']['detail']})")
        for e in res["errors"]:
            print(f"  ERROR: {e}", file=sys.stderr)

    return 0 if res["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
