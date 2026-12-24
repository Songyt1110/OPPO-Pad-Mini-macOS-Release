#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Unified Scenario-Based Verification Router for OPPO Pad Mini (OPD2515) macOS.

Maps every development scenario (A through J) to its fastest accurate offline
(L0/L1) and on-device (L2/L3/L4) verification pipelines:
  A: driver_fw    — Protocol, .310/.500 firmware & driver state machines (L0 HAL replay + L3 net/smoke)
  B: kernel_xnu   — UniXNU 4K kernel, DarwinBoot, Prelink, Root, ABI (L1 HVF+audit + L3 kernel_smoke)
  C: companion_ui — Companion apps, UI, Lock Screen AuthDB, OTA (L1 macOS VM + L2 hot_deploy + pad_ui)
  D: perf_thermal — Performance release & thermal policy vs stock Android (L0 RC sim + L2 sweep + L4 nightly)
  E: battery_lpm  — Battery endurance, deep sleep C4/CL5/SS3 & wake (L0 LPM/power + L3 power + L4 nightly)
  F: bringup_rca  — New hardware bring-up, SMMU, black-box FW & E2/E3 RCA (offline cache + L3 probes)
  G: release_hil  — Multi-branch parallel regression & pre-release gate (L0 all + L3 hil_queue --suite full)
  H: media        — Video (Iris VPU), Camera, Audio (L-19 safe) (L0 video/camera + L3 media suite)
  I: peripherals  — USB-C, DP Alt Mode, FastChg, Pen charger (L0 usb/dp/fastchg/pen + L3 peripherals suite)
  J: build_supply — Build scripts, OTA pipeline, SHNGROOT, .pins & PR hygiene (L0 hygiene + python suites)

Commands:
  list                     — print all 10 scenarios and their L0-L4 verification routes
  detect [--base REF]      — inspect git diff and recommend exact scenarios & commands
  run <scenario|all-l0>    — execute offline (L0/L1) verification for the selected scenario(s)

Zero third-party Python dependencies.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import re
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


@dataclass(frozen=True)
class ScenarioSpec:
    code: str
    slug: str
    title: str
    path_regex: str
    l0_commands: tuple[tuple[str, tuple[str, ...]], ...]
    l1_hint: str
    l2_hint: str
    l3_suite: str
    l4_hint: str


SCENARIOS: tuple[ScenarioSpec, ...] = (
    ScenarioSpec(
        code="A",
        slug="driver_fw",
        title="Driver State Machines & Multi-Version (.310/.500) Firmware",
        path_regex=r"board/opd2515/package/Opd2515(Firmware|FwSlot|Rproc|Bluetooth|Bt|Wifi|Wpa2|Awdl|Sensors|Orient)|configs/.*\.pins|tests/(fw_|bt_|wifi_|awdl_|orient_)",
        l0_commands=(
            ("fw_replay_matrix", (sys.executable, "scripts/run_fw_replay_matrix.py")),
            ("firmware_pins_test", (sys.executable, "-m", "unittest", "tests/test_firmware_pins.py")),
        ),
        l1_hint="N/A (hardware-coupled; use L0 Thin-HAL replay + real .310/.500 images)",
        l2_hint="Runtime serial diagnostics (`bt status`, `s6 wifi status`, `fw survey`)",
        l3_suite="net",
        l4_hint="Include in nightly `hil_queue` regression after L0 passes",
    ),
    ScenarioSpec(
        code="B",
        slug="kernel_xnu",
        title="UniXNU 4K Kernel, DarwinBoot, XnuPrelink, SHNGROOT & ABI",
        path_regex=r"board/opd2515/patches/xnu/|board/opd2515/board\.toml|Opd2515(BootGuard|Ufs|Root|KeyStore|CrashDump)|scripts/(build_shngroot|pack_bootimg|patch_bootimg_args|setup_build)\.py|tests/(test_unixnu_kernel_patches|boot_guard_host_test|ufs_queue_host_test|test_build_shngroot)",
        l0_commands=(
            ("xnu_patch_invariants", (sys.executable, "scripts/test_xnu_hvf.py", "audit")),
            ("shngroot_unittest", (sys.executable, "-m", "unittest", "tests/test_build_shngroot.py")),
        ),
        l1_hint="python3 scripts/test_xnu_hvf.py run-hvf --kernel <kernel.macho> (Apple Silicon HVF + GDB)",
        l2_hint="N/A (requires memory-only fastboot boot)",
        l3_suite="kernel_smoke",
        l4_hint="Gate A/B/C/D + `hil_queue enqueue --suite kernel_smoke --autoreset 300`",
    ),
    ScenarioSpec(
        code="C",
        slug="companion_ui",
        title="Companion Apps, UI, Lock Screen AuthDB & OTA",
        path_regex=r"tools/tablet/|scripts/(pad_ui|ui_harness|hot_deploy|vm_sandbox|ota_local_build|build_ota_manifest|prepare_esp_upgrade)\.py|tests/(unlock_host_test|kbd_|interaction_core|onboarding_core|ota_|update_ui_state|test_pad_ui|test_hot_deploy|test_vm_sandbox)",
        l0_commands=(
            ("hot_deploy_tests", (sys.executable, "-m", "unittest", "tests/test_hot_deploy.py")),
            ("vm_sandbox_tests", (sys.executable, "-m", "unittest", "tests/test_vm_sandbox.py")),
            ("pad_ui_tests", (sys.executable, "-m", "unittest", "tests/test_pad_ui.py")),
        ),
        l1_hint="python3 scripts/vm_sandbox.py unlock-plan / restore <vm> clean (2s APFS snapshot rollback + OPD_UNLOCK_MOCK_HID_PATH)",
        l2_hint="python3 scripts/hot_deploy.py <AppName> --bundle <path> --shot (L-21 atomic swap, 5s zero-reboot)",
        l3_suite="display_ui",
        l4_hint="Final 1-time tablet sign-off verifying L-07 touch_mode, rotation, Adreno rendering, 0 new .ips",
    ),
    ScenarioSpec(
        code="D",
        slug="perf_thermal",
        title="Sustained Performance Release & Thermal Equilibrium vs Stock Android",
        path_regex=r"Opd2515(ThermalPower|PowerProto|GpuProbe|Agx|HwMon)|scripts/(bench_stage7|bench_low_fps|daily_workload|calibrate_thermal_model|sweep_power_matrix|audit_oppo_dts_specs)|tests/(power_host_test|power_thermal_sim|telemetry_host_test|test_daily_workload|test_sweep_power_matrix|test_audit_oppo_dts_specs)",
        l0_commands=(
            ("oppo_dts_spec_audit", (sys.executable, "scripts/audit_oppo_dts_specs.py")),
            ("rc_model_calibration", (sys.executable, "scripts/calibrate_thermal_model.py", "--out", "out/thermal-calibration/model.json")),
            ("public_gate_c_power", (sys.executable, "scripts/preflight_audit.py", "--public", "--gate-c-only")),
            ("daily_workload_tests", (sys.executable, "-m", "unittest", "tests/test_daily_workload.py")),
            ("power_matrix_tests", (sys.executable, "-m", "unittest", "tests/test_sweep_power_matrix.py")),
        ),
        l1_hint="N/A (use L0 2nd-order RC closed-loop sim `power_thermal_sim_host_test` in Gate C)",
        l2_hint="python3 scripts/sweep_power_matrix.py --cool-tsens-c 38 --cool-shell-c 34 (1-boot matrix with cooldown gate)",
        l3_suite="power",
        l4_hint="python3 scripts/nightly_thermal_battery.py (Balanced/Perf 3-burn alignment against capture/android-bench/)",
    ),
    ScenarioSpec(
        code="E",
        slug="battery_lpm",
        title="Battery Endurance, Deep Sleep (C4/CL5/SS3/Screen-Off) & Wake Stability",
        path_regex=r"Opd2515(Lpm|Battery|Buttons|Backlight|Rtc)|scripts/(nightly_thermal_battery|bench_stage7)|scripts/probes/stage7_power\.steps|tests/(lpm_host_test|test_nightly_thermal_battery)",
        l0_commands=(
            ("public_gate_c_lpm", (sys.executable, "scripts/preflight_audit.py", "--public", "--gate-c-only")),
            ("nightly_runner_tests", (sys.executable, "-m", "unittest", "tests/test_nightly_thermal_battery.py")),
        ),
        l1_hint="N/A (PSCI/RPMh/battery require SM8845P hardware)",
        l2_hint="Hot-toggle default OFF (`pm idle c4`, `gpu ifpc on`, `s6 pm sleep 18 chg`)",
        l3_suite="power",
        l4_hint="python3 scripts/nightly_thermal_battery.py --sleep-cycles 30 (chg_suspend net-discharge + E2 auto-escalation)",
    ),
    ScenarioSpec(
        code="F",
        slug="bringup_rca",
        title="Hardware Bring-Up, SMMU, Black-Box Firmware & E2/E3 RCA",
        path_regex=r"scripts/(fw_cache|ko_decompile_cache|ko_disasm_cache|capture_android_runtime|trace_android_live|diff_runtime_trace|collect_logs|report_issue|diag_airdrop|audit_oppo_dts_specs)|docs/HARDWARE_REFERENCE\.md|\.agents/skills/opd2515-(rca|fast-bringup)",
        l0_commands=(
            ("oppo_dts_spec_audit", (sys.executable, "scripts/audit_oppo_dts_specs.py")),
            ("collect_logs_tests", (sys.executable, "-m", "unittest", "tests/test_collect_logs.py")),
            ("report_issue_tests", (sys.executable, "-m", "unittest", "tests/test_report_issue.py")),
        ),
        l1_hint="Check local `capture/oppo-kernel/` (OPPO SM8845P DTS & driver source, docs/DEV_WORKFLOW.md §5.1) first, then offline `fw_cache.py` / `ko_decompile_cache.py` + `diff_runtime_trace.py` (2-boot stall stop-loss)",
        l2_hint="Read-only telemetry dump (`sys snap`, `lpm stats`, `daily_workload.py profile-kernel`)",
        l3_suite="smoke",
        l4_hint="Strict E2 accounting closure >=80% + independent Adversarial Skeptic review before code fix",
    ),
    ScenarioSpec(
        code="G",
        slug="release_hil",
        title="Multi-Branch Parallel HIL Queue & Pre-Release Regression Gate",
        path_regex=r"scripts/(dev_cycle|boot_and_probe|probe_suite|hil_queue|device_lease|setup_worktree|usb_console)|scripts/probes/suites/|tests/(test_probe_suite|test_hil_queue|test_device_lease|test_worktree_support)",
        l0_commands=(
            ("probe_suite_tests", (sys.executable, "-m", "unittest", "tests/test_probe_suite.py")),
            ("hil_queue_tests", (sys.executable, "-m", "unittest", "tests/test_hil_queue.py")),
            ("device_lease_tests", (sys.executable, "-m", "unittest", "tests/test_device_lease.py")),
            ("worktree_tests", (sys.executable, "-m", "unittest", "tests/test_worktree_support.py")),
        ),
        l1_hint="N/A (orchestration layer)",
        l2_hint="python3 scripts/hil_queue.py status / list",
        l3_suite="full",
        l4_hint="python3 scripts/hil_queue.py enqueue --suite full --autoreset 600",
    ),
    ScenarioSpec(
        code="H",
        slug="media",
        title="Media Subsystems: Iris VPU Video, Camera ISP & Audio (L-19 Safe)",
        path_regex=r"Opd2515(Video|Camera|Flash|Audio)|board/opd2515/package/qcom_iris/|qcom/ShengAudioReach|tests/(video_host_test|camera_.*host_test|flash_host_test|iris_(session|media)_host_test)",
        l0_commands=(
            ("public_gate_c_check", (sys.executable, "scripts/preflight_audit.py", "--public", "--gate-c-only")),
        ),
        l1_hint="N/A (VPU/ISP/ADSP require SM8845P; L0 compiles real Iris/Camera/Flash C/C++ codecs under ASan)",
        l2_hint="Read-only `video status`, `camera probe`, `audio` (NEVER `rproc audio stop` with active coreaudiod: L-19)",
        l3_suite="media",
        l4_hint="Include `media` suite in pre-release `hil_queue` batch",
    ),
    ScenarioSpec(
        code="I",
        slug="peripherals",
        title="USB-C xHCI/ECM, DisplayPort Alt Mode, FastChg & Stylus/Pen Charger",
        path_regex=r"Opd2515(Usb|Xhci|Ethernet|Dp|Aux|FastChg|Ufcs|PenChg|Stylus)|tests/(usb_host_test|dp_host_test|aux_host_test|fastchg_host_test|fastchg_worker_host_test|ufcs_host_test|penchg_host_test|stylus_host_test)",
        l0_commands=(
            ("public_gate_c_check", (sys.executable, "scripts/preflight_audit.py", "--public", "--gate-c-only")),
        ),
        l1_hint="N/A (L0 runs USB/DP/AUX/FastChg/PenChg/Stylus production headers under ASan/UBSan)",
        l2_hint="Read-only `usb status`, `dp status`, `fastchg status`, `penchg status`",
        l3_suite="peripherals",
        l4_hint="python3 scripts/hil_queue.py enqueue --suite peripherals --autoreset 300",
    ),
    ScenarioSpec(
        code="J",
        slug="build_supply",
        title="Build Pipeline, PR Hygiene, Policy, License Compliance & Runtime Inputs",
        path_regex=r"scripts/(check_pr_hygiene|check_pr_policy|preflight_audit|prepare_runtime_inputs|extract_vendor_fw|ota_local_build|build_ota_manifest|verify_scenario|audit_oppo_dts_specs)|\.github/workflows/|docs/VERIFICATION_ARCHITECTURE\.md|tests/test_(check_pr_hygiene|check_pr_policy|license_compliance|runtime_inputs_helper|ota_local_build|verify_scenario|audit_oppo_dts_specs)",
        l0_commands=(
            ("hygiene_tests", (sys.executable, "-m", "unittest", "tests/test_check_pr_hygiene.py")),
            ("policy_tests", (sys.executable, "-m", "unittest", "tests/test_check_pr_policy.py")),
            ("license_tests", (sys.executable, "-m", "unittest", "tests/test_license_compliance.py")),
            ("runtime_inputs_tests", (sys.executable, "-m", "unittest", "tests/test_runtime_inputs_helper.py")),
            ("verify_scenario_tests", (sys.executable, "-m", "unittest", "tests/test_verify_scenario.py")),
            ("oppo_dts_audit_tests", (sys.executable, "-m", "unittest", "tests/test_audit_oppo_dts_specs.py")),
        ),
        l1_hint="python3 scripts/check_pr_hygiene.py --base origin/main --head HEAD",
        l2_hint="N/A (host-only supply chain & policy checks)",
        l3_suite="smoke",
        l4_hint="Enforced on every PR in GitHub Actions",
    ),
)


def lookup_scenario(key: str) -> ScenarioSpec:
    low = key.strip().lower()
    for sc in SCENARIOS:
        if sc.code.lower() == low or sc.slug.lower() == low:
            return sc
    raise KeyError(f"Unknown scenario '{key}'. Use `verify_scenario.py list` to see A-J.")


def detect_changed_files(base_ref: str | None) -> list[str]:
    candidates = [base_ref] if base_ref else ["main", "origin/main"]
    resolved_ref: str | None = None
    for cand in candidates:
        chk = subprocess.run(
            ["git", "rev-parse", "--verify", "--quiet", f"{cand}^{{commit}}"],
            cwd=str(ROOT),
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        if chk.returncode == 0:
            resolved_ref = cand
            break
    if resolved_ref is None:
        raise RuntimeError(f"Base git ref not found (tried: {', '.join(candidates)})")

    r = subprocess.run(
        ["git", "diff", "--name-only", f"{resolved_ref}...HEAD"],
        cwd=str(ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    if r.returncode != 0:
        raise RuntimeError(f"git diff against '{resolved_ref}' failed: {r.stderr.strip()}")
    files = [ln.strip() for ln in r.stdout.splitlines() if ln.strip()]
    r2 = subprocess.run(
        ["git", "status", "--porcelain"],
        cwd=str(ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    if r2.returncode == 0:
        for ln in r2.stdout.splitlines():
            if len(ln) >= 4:
                p = ln[3:].strip().split(" -> ")[-1]
                if p and p not in files:
                    files.append(p)
    return sorted(files)


def match_scenarios_for_paths(paths: list[str]) -> list[ScenarioSpec]:
    matched: list[ScenarioSpec] = []
    for sc in SCENARIOS:
        rx = re.compile(sc.path_regex)
        if any(rx.search(p) for p in paths):
            matched.append(sc)
    return matched


def run_scenario_l0(specs: list[ScenarioSpec], *, dry_run: bool = False) -> dict:
    ran: set[tuple[str, ...]] = set()
    steps: list[dict] = []
    overall_ok = True

    for sc in specs:
        for label, argv in sc.l0_commands:
            if argv in ran:
                continue
            ran.add(argv)
            if dry_run:
                steps.append({"scenario": sc.code, "label": label, "argv": list(argv), "status": "DRY-RUN", "rc": 0})
                continue
            t0 = time.monotonic()
            r = subprocess.run(list(argv), cwd=str(ROOT), stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            dt = round(time.monotonic() - t0, 2)
            ok = r.returncode == 0
            if not ok:
                overall_ok = False
            tail = ((r.stdout + "\n" + r.stderr).strip().splitlines() or [""])[-5:]
            steps.append({
                "scenario": sc.code,
                "label": label,
                "argv": list(argv),
                "status": "PASS" if ok else "FAIL",
                "rc": r.returncode,
                "duration_s": dt,
                "tail": tail,
            })

    return {
        "ok": overall_ok,
        "scenarios": [f"{s.code}:{s.slug}" for s in specs],
        "recommended_l3_suites": sorted({s.l3_suite for s in specs}),
        "steps": steps,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)

    sp_ls = sub.add_parser("list", help="List all verification scenarios (A-J)")
    sp_ls.add_argument("--json", action="store_true")

    sp_dt = sub.add_parser("detect", help="Detect impacted scenarios from git diff")
    sp_dt.add_argument("--base", default=None, help="Base git ref (default: auto main -> origin/main)")
    sp_dt.add_argument("--paths", nargs="*", default=None, help="Optional explicit file paths instead of git diff")
    sp_dt.add_argument("--json", action="store_true")

    sp_rn = sub.add_parser("run", help="Run L0 offline verification for one or more scenarios (or 'all-l0')")
    sp_rn.add_argument("targets", nargs="+", help="Scenario code/slug (e.g. A, driver_fw, C, D) or 'all-l0'")
    sp_rn.add_argument("--dry-run", action="store_true")
    sp_rn.add_argument("--json", action="store_true")

    args = ap.parse_args()

    if args.cmd == "list":
        if args.json:
            print(json.dumps([
                {
                    "code": s.code,
                    "slug": s.slug,
                    "title": s.title,
                    "l1_hint": s.l1_hint,
                    "l2_hint": s.l2_hint,
                    "l3_suite": s.l3_suite,
                    "l4_hint": s.l4_hint,
                }
                for s in SCENARIOS
            ], indent=2))
        else:
            for s in SCENARIOS:
                print(f"[{s.code}] {s.slug:13s} (L3 suite: {s.l3_suite:12s}) — {s.title}")
        return 0

    if args.cmd == "detect":
        paths = list(args.paths) if args.paths is not None else detect_changed_files(args.base)
        matched = match_scenarios_for_paths(paths)
        payload = {
            "changed_files": len(paths),
            "matched": [{"code": s.code, "slug": s.slug, "l3_suite": s.l3_suite, "l1_hint": s.l1_hint, "l2_hint": s.l2_hint} for s in matched],
            "recommended_l3_suites": sorted({s.l3_suite for s in matched}),
        }
        if args.json:
            print(json.dumps(payload, indent=2))
        else:
            print(f"Changed files: {len(paths)} | Matched scenarios: {len(matched)}")
            for s in matched:
                print(f"  [{s.code}] {s.slug:13s} -> L3 suite={s.l3_suite} | L2: {s.l2_hint}")
        return 0

    if args.cmd == "run":
        specs: list[ScenarioSpec] = []
        if "all-l0" in args.targets:
            specs = list(SCENARIOS)
        else:
            for t in args.targets:
                sc = lookup_scenario(t)
                if sc not in specs:
                    specs.append(sc)
        res = run_scenario_l0(specs, dry_run=args.dry_run)
        if args.json:
            print(json.dumps(res, indent=2))
        else:
            print(f"=== verify_scenario run ({', '.join(res['scenarios'])}) ===")
            for st in res["steps"]:
                dur = f" ({st['duration_s']}s)" if "duration_s" in st else ""
                print(f"  [{st['status']:7s}] [{st['scenario']}] {st['label']}{dur}")
                if st["status"] == "FAIL":
                    for ln in st.get("tail", []):
                        print(f"            {ln}")
            print(f"Recommended L3 HIL suites: {', '.join(res['recommended_l3_suites'])}")
        return 0 if res["ok"] else 4

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
