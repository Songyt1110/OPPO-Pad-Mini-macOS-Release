#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""L0.1 Real Production Firmware Loader Replay Matrix Runner.

Compiles the REAL kernel production sources (`Opd2515Firmware.c` + `qcom/FatVolume.c` +
`qcom/QcomMdt.c`) with ASan/UBSan via `tests/fw_loader_replay_host_test.c` and runs:
  1. Portable Gate C synthetic dual-slot GPT + FAT16 + split MDT + BT rampatch tests.
  2. When local gitignored `capture/` ColorOS firmware images exist (e.g. `.500`
     `bluetooth.img` & `modem.img`), mounts and exercises them directly through
     the EXACT same production kernel firmware loader!

Zero third-party Python dependencies.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def build_replay_binary(out_bin: Path) -> None:
    cmd = [
        "clang",
        "-std=c11",
        "-O1",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-fsanitize=address,undefined",
        "-fno-omit-frame-pointer",
        "-DOPD_HOST_TEST=1",
        f"-I{ROOT / 'tests/host_shims'}",
        f"-I{ROOT / 'board/opd2515/package'}",
        str(ROOT / "tests/fw_loader_replay_host_test.c"),
        str(ROOT / "board/opd2515/package/Opd2515Firmware.c"),
        str(ROOT / "board/opd2515/package/qcom/FatVolume.c"),
        str(ROOT / "board/opd2515/package/qcom/QcomMdt.c"),
        "-o",
        str(out_bin),
    ]
    subprocess.run(cmd, check=True)


def run_matrix(*, require_local: bool = False, as_json: bool = False) -> int:
    results: list[dict] = []
    with tempfile.TemporaryDirectory(prefix="opd-fw-replay-") as td:
        bin_path = Path(td) / "fw_loader_replay_host_test"
        build_replay_binary(bin_path)

        # 1. Portable synthetic suite (always runs)
        r0 = subprocess.run([str(bin_path)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        results.append({
            "case": "portable_synthetic_dual_slot_and_fault_injection",
            "status": "PASS" if r0.returncode == 0 else "FAIL",
            "rc": r0.returncode,
            "output": (r0.stdout + r0.stderr).strip(),
        })

        # 2. Local ColorOS 16.0.10.500 real partition images (if present in gitignored capture/)
        capture_root = ROOT / "capture"
        if not capture_root.is_dir() and (ROOT.parent / "capture").is_dir():
            capture_root = ROOT.parent / "capture"
        ota500 = capture_root / "ota-16.0.10.500/imgs"
        bt500 = ota500 / "bluetooth.img"
        modem500 = ota500 / "modem.img"
        if bt500.is_file() and modem500.is_file():
            for slot in ("a", "b"):
                cmd = [
                    str(bin_path),
                    "--slot", slot,
                    "--real-part", f"bluetooth_{slot}={bt500}",
                    "--real-part", f"modem_{slot}={modem500}",
                    "--read-slot", "bluetooth:image/ornbtfw10.tlv",
                    "--read-slot", "bluetooth:image/ornbtfw10.mbn",
                    "--read-slot", "bluetooth:image/ornnv10.bin",
                    "--open", "modem:wcn7750/wpss",
                    "--open", "modem:adsp",
                ]
                r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
                results.append({
                    "case": f"real_coloros_500_slot_{slot}",
                    "status": "PASS" if r.returncode == 0 else "FAIL",
                    "rc": r.returncode,
                    "output": (r.stdout + r.stderr).strip(),
                })
        elif require_local:
            results.append({
                "case": "real_coloros_500",
                "status": "FAIL",
                "rc": 2,
                "output": f"Local .500 images not found under {ota500}",
            })
        else:
            results.append({
                "case": "real_coloros_500",
                "status": "SKIPPED",
                "rc": 0,
                "output": "gitignored capture/ota-16.0.10.500/imgs not present (public mode)",
            })

    ok = all(r["status"] in ("PASS", "SKIPPED") for r in results)
    if as_json:
        print(json.dumps({"ok": ok, "cases": results}, indent=2))
    else:
        for r in results:
            print(f"[{r['status']:7s}] {r['case']}")
            for ln in r["output"].splitlines():
                print(f"          {ln}")
    return 0 if ok else 4


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--require-local", action="store_true", help="Fail if local capture/ .500 images are absent")
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args()
    return run_matrix(require_local=args.require_local, as_json=args.json)


if __name__ == "__main__":
    raise SystemExit(main())
