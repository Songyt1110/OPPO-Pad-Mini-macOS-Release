#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""L1 Apple Silicon macOS VM Snapshot Sandbox Controller for OPD2515 Companion Apps.

Wraps `tart` (Apple Virtualization.framework) with APFS Copy-on-Write instant
snapshot/restore so high-risk macOS system interactions — lock screen
AuthorizationDB (`OPDUnlock`), dual-slot OTA (`OPDUpdater`), LaunchAgent L-21
atomic updates (`OPDTouchControl`), and input method UI (`OPDInputMethod`) —
can be developed, broken, and rolled back in ~2 seconds on the Mac host without
risking the physical OPD2515 tablet.

Zero third-party Python dependencies.
"""
from __future__ import annotations

import argparse
import json
import os
import shlex
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_BASE_IMAGE = "ghcr.io/cirruslabs/macos-tahoe-vanilla:26.6.2"
DEFAULT_VM_NAME = "opd2515-sandbox"
DEFAULT_SNAP_SUFFIX = "-snap-"


def find_tart() -> str | None:
    found = shutil.which("tart")
    if found:
        return found
    for cand in (
        Path.home() / ".local/bin/tart",
        Path("/opt/homebrew/bin/tart"),
        Path("/usr/local/bin/tart"),
    ):
        if cand.is_file() and os.access(cand, os.X_OK):
            return str(cand)
    return None


def _run_tart(tart_bin: str, args: list[str], *, timeout: float = 120.0) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [tart_bin, *args],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=timeout,
    )


def list_tart_vms(tart_bin: str) -> list[dict]:
    res = _run_tart(tart_bin, ["list", "--format", "json"], timeout=15.0)
    if res.returncode == 0:
        try:
            data = json.loads(res.stdout)
            if isinstance(data, list):
                return data
        except json.JSONDecodeError:
            pass
    # Fallback plain-text parser
    res2 = _run_tart(tart_bin, ["list"], timeout=15.0)
    vms: list[dict] = []
    if res2.returncode != 0:
        return vms
    for ln in res2.stdout.splitlines()[1:]:
        parts = ln.split()
        if len(parts) >= 2:
            vms.append({"Source": parts[0], "Name": parts[1], "State": parts[-1]})
    return vms


def snap_vm_name(vm_name: str, snap_name: str) -> str:
    safe_snap = "".join(ch if ch.isalnum() or ch in "._-" else "-" for ch in snap_name).strip("-")
    if not safe_snap:
        raise ValueError("Invalid snapshot name")
    return f"{vm_name}{DEFAULT_SNAP_SUFFIX}{safe_snap}"


def detect_default_base(vms: list[dict]) -> str:
    for vm in vms:
        name = str(vm.get("Name") or "")
        if "macos" in name.lower() and ":" in name:
            return name
    return DEFAULT_BASE_IMAGE


def build_status(tart_bin: str | None) -> dict:
    if not tart_bin:
        return {
            "ready": False,
            "tart": None,
            "vms": [],
            "recommended_base": DEFAULT_BASE_IMAGE,
            "hint": "Install tart (Apple Virtualization.framework CLI) to enable L1 macOS VM snapshot sandboxes.",
        }
    vms = list_tart_vms(tart_bin)
    macos_bases = [
        str(vm.get("Name")) for vm in vms
        if "macos" in str(vm.get("Name") or "").lower()
    ]
    return {
        "ready": True,
        "tart": tart_bin,
        "vm_count": len(vms),
        "macos_images": macos_bases,
        "recommended_base": detect_default_base(vms),
        "vms": vms,
    }


def _vm_ip(tart_bin: str, vm_name: str, wait_sec: int = 30) -> str:
    res = _run_tart(tart_bin, ["ip", "--wait", str(wait_sec), vm_name], timeout=wait_sec + 10.0)
    if res.returncode != 0 or not res.stdout.strip():
        raise RuntimeError(f"Could not obtain IP for VM '{vm_name}': {res.stderr.strip()}")
    return res.stdout.strip().splitlines()[-1].strip()


def ssh_run_in_vm(
    ip: str,
    command: str,
    *,
    user: str = "admin",
    timeout: float = 120.0,
) -> subprocess.CompletedProcess[str]:
    argv = [
        "ssh",
        "-o", "BatchMode=yes",
        "-o", "ConnectTimeout=8",
        "-o", "StrictHostKeyChecking=no",
        "-o", "UserKnownHostsFile=/dev/null",
        f"{user}@{ip}",
        command,
    ]
    return subprocess.run(argv, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=timeout)


def format_vm_run_command(cmd_parts: list[str]) -> str:
    """Format SSH command string: single element is a shell command verbatim; multiple are argv-quoted."""
    if not cmd_parts:
        raise ValueError("Empty command")
    if len(cmd_parts) == 1:
        return cmd_parts[0]
    return " ".join(shlex.quote(c) for c in cmd_parts)


def find_vm_entry(vms: list[dict], vm_name: str) -> dict | None:
    for vm in vms:
        if str(vm.get("Name") or "") == vm_name:
            return vm
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)

    sp_st = sub.add_parser("status", help="Inspect tart availability and local macOS VM images")
    sp_st.add_argument("--json", action="store_true")

    sp_init = sub.add_parser("init", help="Clone a fresh sandbox VM + clean APFS snapshot from a base image")
    sp_init.add_argument("--base", default=None, help="Base tart image name or IPSW path")
    sp_init.add_argument("--name", default=DEFAULT_VM_NAME)
    sp_init.add_argument("--snap", default="clean", help="Initial snapshot name (default: clean)")
    sp_init.add_argument("--dry-run", action="store_true")
    sp_init.add_argument("--json", action="store_true")

    sp_sn = sub.add_parser("snapshot", help="Take an instant APFS CoW snapshot of a stopped sandbox VM")
    sp_sn.add_argument("name")
    sp_sn.add_argument("snap")
    sp_sn.add_argument("--dry-run", action="store_true")

    sp_rs = sub.add_parser("restore", help="Instant ~2s rollback of a sandbox VM to a saved snapshot")
    sp_rs.add_argument("name")
    sp_rs.add_argument("snap")
    sp_rs.add_argument("--dry-run", action="store_true")

    sp_run = sub.add_parser("run", help="Execute a shell command inside a running sandbox VM over SSH")
    sp_run.add_argument("name")
    sp_run.add_argument("--user", default="admin")
    sp_run.add_argument("--dry-run", action="store_true")
    sp_run.add_argument("command", nargs=argparse.REMAINDER)

    sp_plan = sub.add_parser("unlock-plan", help="Print the L1 OPDUnlock lock-screen VM test plan (with Mock HID)")
    sp_plan.add_argument("--name", default=DEFAULT_VM_NAME)
    sp_plan.add_argument("--snap", default="clean")
    sp_plan.add_argument("--json", action="store_true")

    args = ap.parse_args()
    tart_bin = find_tart()

    if args.cmd == "status":
        st = build_status(tart_bin)
        if args.json:
            print(json.dumps(st, indent=2))
        else:
            print(f"L1 macOS VM Sandbox ready={st['ready']} tart={st['tart']}")
            print(f"  Recommended base: {st['recommended_base']}")
            if st.get("macos_images"):
                print(f"  Cached macOS images ({len(st['macos_images'])}):")
                for img in st["macos_images"]:
                    print(f"    - {img}")
            elif st.get("hint"):
                print(f"  Hint: {st['hint']}")
        return 0 if st["ready"] else 2

    if args.cmd == "unlock-plan":
        sn = snap_vm_name(args.name, args.snap)
        plan = {
            "vm": args.name,
            "clean_snapshot": sn,
            "env": {
                "OPD_UNLOCK_MOCK_HID_PATH": "/tmp/opd-unlock-mock-hid.json",
            },
            "steps": [
                f"vm_sandbox.py restore {args.name} {args.snap}",
                f"tart run --no-graphics {args.name} (background) & wait for tart ip",
                "Push OPDUnlock binaries + restore_authdb.sh into VM",
                "Enable AuthorizationDB mechanism & verify SHA-256 backup",
                "Exercise lock/unlock cycle, wrong-PIN lockout, re-entry latch, and Mock HID touch_mode save/restore",
                "Run sudo bash restore_authdb.sh --no-restart & verify clean plist restoration",
                f"Stop VM & restore {args.name} to {args.snap} (2s rollback)",
            ],
            "tablet_final_signoff_only": [
                "Verify physical 0x27c6:0x9969 kDevControl touch_mode restore (L-07)",
                "Verify physical display rotation coordinates & AdrenoMetal LoginWindow rendering",
                "Verify true screen-off DPU wake into lock screen",
            ],
        }
        if args.json:
            print(json.dumps(plan, indent=2))
        else:
            print(f"=== L1 OPDUnlock VM Test Plan ({args.name} / snap={args.snap}) ===")
            for i, s in enumerate(plan["steps"], 1):
                print(f"  {i}. {s}")
            print("  Remaining tablet-only sign-off (10%):")
            for s in plan["tablet_final_signoff_only"]:
                print(f"    - {s}")
        return 0

    if not tart_bin:
        raise SystemExit("ERROR: `tart` binary not found in PATH or ~/.local/bin/tart")

    if args.cmd == "init":
        vms = list_tart_vms(tart_bin)
        base = args.base or detect_default_base(vms)
        sn = snap_vm_name(args.name, args.snap)
        cmds = [
            [tart_bin, "clone", base, args.name],
            [tart_bin, "clone", args.name, sn],
        ]
        if args.dry_run:
            payload = {"dry_run": True, "base": base, "vm": args.name, "snapshot": sn, "commands": cmds}
            if args.json:
                print(json.dumps(payload, indent=2))
            else:
                for c in cmds:
                    print("  " + " ".join(shlex.quote(x) for x in c))
            return 0
        for c in cmds:
            r = _run_tart(c[0], c[1:], timeout=300.0)
            if r.returncode != 0:
                raise SystemExit(f"ERROR running {' '.join(c)}: {r.stderr.strip()}")
        print(f"Initialized sandbox '{args.name}' and clean snapshot '{sn}' from '{base}'")
        return 0

    if args.cmd == "snapshot":
        sn = snap_vm_name(args.name, args.snap)
        staging = f"{sn}.tmp-{os.getpid()}"
        cmds = [
            [tart_bin, "clone", args.name, staging],
            [tart_bin, "delete", sn],
            [tart_bin, "rename", staging, sn],
        ]
        if args.dry_run:
            print(json.dumps({"dry_run": True, "commands": cmds}, indent=2))
            return 0
        vms = list_tart_vms(tart_bin)
        src_vm = find_vm_entry(vms, args.name)
        if src_vm is None:
            raise SystemExit(f"ERROR: source VM '{args.name}' not found; refusing to overwrite snapshot '{sn}'")
        if str(src_vm.get("State") or "").lower() == "running":
            raise SystemExit(f"ERROR: source VM '{args.name}' is running; stop it cleanly before snapshotting")
        r = _run_tart(tart_bin, ["clone", args.name, staging], timeout=120.0)
        if r.returncode != 0:
            raise SystemExit(f"ERROR cloning '{args.name}' -> staging '{staging}': {r.stderr.strip()}")
        if find_vm_entry(vms, sn) is not None:
            rd = _run_tart(tart_bin, ["delete", sn], timeout=30.0)
            if rd.returncode != 0:
                _run_tart(tart_bin, ["delete", staging], timeout=30.0)
                raise SystemExit(f"ERROR deleting old snapshot '{sn}': {rd.stderr.strip()}")
        rr = _run_tart(tart_bin, ["rename", staging, sn], timeout=30.0)
        if rr.returncode != 0:
            raise SystemExit(f"ERROR promoting staging snapshot '{staging}' -> '{sn}': {rr.stderr.strip()}")
        print(f"Snapshot saved: {sn}")
        return 0

    if args.cmd == "restore":
        sn = snap_vm_name(args.name, args.snap)
        cmds = [
            [tart_bin, "stop", args.name],
            [tart_bin, "delete", args.name],
            [tart_bin, "clone", sn, args.name],
        ]
        if args.dry_run:
            print(json.dumps({"dry_run": True, "commands": cmds}, indent=2))
            return 0
        vms = list_tart_vms(tart_bin)
        if find_vm_entry(vms, sn) is None:
            raise SystemExit(f"ERROR: snapshot '{sn}' does not exist; refusing to delete '{args.name}'")
        t0 = time.monotonic()
        cur_vm = find_vm_entry(vms, args.name)
        if cur_vm is not None:
            if str(cur_vm.get("State") or "").lower() == "running":
                rs = _run_tart(tart_bin, ["stop", args.name], timeout=30.0)
                if rs.returncode != 0:
                    raise SystemExit(f"ERROR stopping '{args.name}': {rs.stderr.strip()}")
            rd = _run_tart(tart_bin, ["delete", args.name], timeout=30.0)
            if rd.returncode != 0:
                raise SystemExit(f"ERROR deleting '{args.name}': {rd.stderr.strip()}")
        r = _run_tart(tart_bin, ["clone", sn, args.name], timeout=120.0)
        if r.returncode != 0:
            raise SystemExit(f"ERROR restoring '{args.name}' from '{sn}': {r.stderr.strip()}")
        print(f"Restored '{args.name}' from '{sn}' in {time.monotonic() - t0:.2f}s")
        return 0

    if args.cmd == "run":
        cmd_parts = list(args.command)
        if cmd_parts and cmd_parts[0] == "--":
            cmd_parts = cmd_parts[1:]
        if not cmd_parts:
            raise SystemExit("ERROR: pass a command after --")
        cmd_str = format_vm_run_command(cmd_parts)
        if args.dry_run:
            print(json.dumps({"dry_run": True, "vm": args.name, "user": args.user, "command": cmd_str}, indent=2))
            return 0
        ip = _vm_ip(tart_bin, args.name)
        r = ssh_run_in_vm(ip, cmd_str, user=args.user)
        sys.stdout.write(r.stdout)
        sys.stderr.write(r.stderr)
        return r.returncode

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
