#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""L2 Zero-Reboot Companion App/Daemon Hot-Deploy & Visual Verification Runner for OPD2515.

Enforces `docs/LESSONS_LEARNED.md` L-21 atomically:
  1. Stages a companion app bundle or standalone daemon binary into `/tmp/opd-hot-<name>.stage/`
     on the tablet (handling both `.app` bundles and standalone LaunchDaemons like `opd-unlockd`
     and `opd-updater`, with `COPYFILE_DISABLE=1` to avoid `._*` AppleDouble pollution).
  2. Atomically swaps the destination on disk BEFORE restarting the process (`pkill -x <proc>`),
     wrapping all privileged operations in a SINGLE `sudo` subshell so non-TTY `--sudo-file`
     works reliably without losing TTY tickets.
  3. Verifies live mapped binary path via `lsof -p <pid>` (running under `sudo` for root
     LaunchDaemons), verifies binary byte-size matches the deployed artifact (L-21), checks
     process count, and compares tablet-side `.ips` crash reports against a pre-deploy snapshot
     (immune to host-vs-tablet clock skew and failing loudly if SSH snapshot fails).
  4. Acquires `scripts/device_lease.py` (`exclusive-ui`) automatically on direct invocations.
  5. Supports `--verify-only` (100% read-only audit) and `--dry-run`.

Zero third-party Python dependencies.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import datetime
import json
import os
import re
import shlex
import subprocess
import sys
import tempfile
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


@dataclass(frozen=True)
class CompanionSpec:
    name: str
    artifact_name: str
    process_name: str
    source_dir: str
    build_script: str
    install_dir: str
    binary_relpath: str
    is_bundle: bool = True
    needs_sudo: bool = False
    chown_root: bool = False
    is_keepalive: bool = True

    @property
    def remote_artifact_path(self) -> str:
        return f"{self.install_dir}/{self.artifact_name}"

    @property
    def remote_binary_path(self) -> str:
        if not self.binary_relpath:
            return self.remote_artifact_path
        return f"{self.remote_artifact_path}/{self.binary_relpath}"


COMPANIONS: dict[str, CompanionSpec] = {
    "OPDTouchControl": CompanionSpec(
        name="OPDTouchControl",
        artifact_name="OPDTouchControl.app",
        process_name="OPDTouchControl",
        source_dir="tools/tablet/OPDTouchControl",
        build_script="tools/tablet/OPDTouchControl/build_and_install.sh",
        install_dir="/Applications",
        binary_relpath="Contents/MacOS/OPDTouchControl",
    ),
    "OPDInputMethod": CompanionSpec(
        name="OPDInputMethod",
        artifact_name="OPDInputMethod.app",
        process_name="OPDInputMethod",
        source_dir="tools/tablet/OPDInputMethod",
        build_script="tools/tablet/OPDInputMethod/build_and_install.sh",
        install_dir="/Library/Input Methods",
        binary_relpath="Contents/MacOS/OPDInputMethod",
        needs_sudo=True,
        chown_root=True,
        is_keepalive=False,  # InputMethodKit launches on-demand when IMK activates
    ),
    "OPDPenBridge": CompanionSpec(
        name="OPDPenBridge",
        artifact_name="OPDPenBridge.app",
        process_name="OPDPenBridge",
        source_dir="tools/tablet/OPDPenBridge",
        build_script="tools/tablet/OPDPenBridge/build_and_install.sh",
        install_dir="/Applications",
        binary_relpath="Contents/MacOS/OPDPenBridge",
    ),
    "OPDUnlockPlugin": CompanionSpec(
        name="OPDUnlockPlugin",
        artifact_name="OPDUnlockPlugin.bundle",
        process_name="SecurityAgent",
        source_dir="tools/tablet/OPDUnlock",
        build_script="tools/tablet/OPDUnlock/build_and_install.sh",
        install_dir="/Library/Security/SecurityAgentPlugins",
        binary_relpath="Contents/MacOS/OPDUnlockPlugin",
        needs_sudo=True,
        chown_root=True,
        is_keepalive=False,
    ),
    "OPDUnlock": CompanionSpec(
        name="OPDUnlock",
        artifact_name="opd-unlockd",
        process_name="opd-unlockd",
        source_dir="tools/tablet/OPDUnlock",
        build_script="tools/tablet/OPDUnlock/build_and_install.sh",
        install_dir="/Library/Application Support/org.unixnu.OPDUnlock",
        binary_relpath="",
        is_bundle=False,
        needs_sudo=True,
        chown_root=True,
        is_keepalive=True,
    ),
    "OPDUpdater": CompanionSpec(
        name="OPDUpdater",
        artifact_name="opd-updater",
        process_name="opd-updater",
        source_dir="tools/tablet/OPDUpdater",
        build_script="tools/tablet/OPDUpdater/build_and_install.sh",
        install_dir="/Library/Application Support/org.unixnu.OPDUpdater",
        binary_relpath="",
        is_bundle=False,
        needs_sudo=True,
        chown_root=True,
        is_keepalive=True,
    ),
    "OPDMark": CompanionSpec(
        name="OPDMark",
        artifact_name="OPDMark.app",
        process_name="OPDMark",
        source_dir="tools/tablet/OPDMark",
        build_script="tools/tablet/OPDMark/build.sh",
        install_dir="/Applications",
        binary_relpath="Contents/MacOS/OPDMark",
        is_keepalive=False,
    ),
}


def resolve_companion(name: str) -> CompanionSpec:
    for key, spec in COMPANIONS.items():
        if key.lower() == name.lower() or spec.artifact_name.lower() == name.lower():
            return spec
    raise KeyError(f"Unknown companion app '{name}'. Valid: {', '.join(sorted(COMPANIONS))}")


def _wrap_single_sudo(inner_script: str, *, needs_sudo: bool, use_sudo_stdin: bool) -> str:
    if not needs_sudo:
        return inner_script
    sudo_prefix = "sudo -S -p '' " if use_sudo_stdin else "sudo -n "
    return f"{sudo_prefix}bash -euo pipefail -c {shlex.quote(inner_script)}"


def build_atomic_swap_shell(spec: CompanionSpec, remote_tar: str, *, use_sudo_stdin: bool = False) -> str:
    """Return L-21 compliant remote shell script: extract -> chown -> atomic swap -> pkill.

    All privileged operations run inside ONE `sudo` subshell so non-TTY SSH with
    `--sudo-file` consumes the single password line cleanly.
    """
    stage_dir = f"/tmp/opd-hot-{spec.name}.stage"
    staged_item = f"{stage_dir}/{spec.artifact_name}"
    dst = spec.remote_artifact_path
    old = f"{dst}.old"
    test_flag = "-d" if spec.is_bundle else "-f"

    inner_lines = [
        f"rm -rf {shlex.quote(stage_dir)} && mkdir -p {shlex.quote(stage_dir)}",
        f"tar -xzf {shlex.quote(remote_tar)} -C {shlex.quote(stage_dir)}",
        f"test {test_flag} {shlex.quote(staged_item)}",
        f"mkdir -p {shlex.quote(spec.install_dir)}",
    ]
    if spec.chown_root:
        inner_lines.append(f"chown -R root:wheel {shlex.quote(staged_item)}")
    inner_lines.extend([
        f"rm -rf {shlex.quote(old)}",
        f"if [ -e {shlex.quote(dst)} ]; then mv {shlex.quote(dst)} {shlex.quote(old)}; fi",
        f"mv {shlex.quote(staged_item)} {shlex.quote(dst)}",
        f"rm -rf {shlex.quote(old)} {shlex.quote(stage_dir)} {shlex.quote(remote_tar)}",
    ])
    if spec.is_keepalive:
        inner_lines.append(f"pkill -x {shlex.quote(spec.process_name)} || true")
        inner_lines.append("sleep 2")

    inner = "\n".join(inner_lines)
    if spec.needs_sudo:
        return _wrap_single_sudo(inner, needs_sudo=True, use_sudo_stdin=use_sudo_stdin)
    return "set -euo pipefail\n" + inner


def build_verify_shell(spec: CompanionSpec, *, use_sudo_stdin: bool = False) -> str:
    """Build remote verification command (using a single sudo subshell for root daemons)."""
    bin_path = spec.remote_binary_path
    grep_pat = f"Contents/MacOS/|{re.escape(Path(bin_path).name)}"
    inner = (
        f"pids=$(pgrep -x {shlex.quote(spec.process_name)} || true)\n"
        "echo PIDS:$pids\n"
        f"if [ -f {shlex.quote(bin_path)} ]; then stat -f 'BYTES:%z' {shlex.quote(bin_path)}; fi\n"
        "first=$(printf '%s\\n' $pids | head -n 1)\n"
        f"if [ -n \"$first\" ]; then lsof -p \"$first\" 2>/dev/null | grep -E {shlex.quote(grep_pat)} || true; fi"
    )
    return _wrap_single_sudo(inner, needs_sudo=spec.needs_sudo, use_sudo_stdin=use_sudo_stdin)


def parse_lsof_audit(lsof_output: str, expected_binary_path: str) -> dict:
    """Verify live process mapped binary matches expected path and has no .old ghost inode."""
    matched_expected = False
    ghost_old_paths: list[str] = []
    mapped_binaries: list[str] = []

    for raw in lsof_output.splitlines():
        line = raw.strip()
        if not line or "/" not in line:
            continue
        idx = line.find("/")
        path = line[idx:].strip()
        if "/Contents/MacOS/" not in path and path != expected_binary_path and not path.endswith(Path(expected_binary_path).name):
            continue
        mapped_binaries.append(path)
        if ".old/" in path or path.endswith(".old") or ".app.old" in path or ".bundle.old" in path:
            ghost_old_paths.append(path)
        if path == expected_binary_path:
            matched_expected = True

    return {
        "ok": matched_expected and len(ghost_old_paths) == 0,
        "expected": expected_binary_path,
        "matched_expected": matched_expected,
        "ghost_old_paths": sorted(set(ghost_old_paths)),
        "mapped_binaries": sorted(set(mapped_binaries)),
    }


def _pad_ssh(cmd: str, *, stdin_text: str | None = None, timeout: float = 30.0) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(ROOT / "scripts/pad_connect.py"), "ssh", cmd],
        cwd=str(ROOT),
        input=stdin_text,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=timeout,
    )


def _pad_scp(local_path: Path, remote_path: str, *, timeout: float = 60.0) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(ROOT / "scripts/pad_connect.py"), "scp", str(local_path), f"pad:{remote_path}"],
        cwd=str(ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=timeout,
    )


def snapshot_remote_ips() -> set[str] | None:
    """Snapshot existing `.ips` filenames on the tablet. Returns None if SSH query fails."""
    cmd = (
        "python3 -c 'import glob,os; "
        "dirs=[\"/Library/Logs/DiagnosticReports\", os.path.expanduser(\"~/Library/Logs/DiagnosticReports\")]; "
        "print(\"\\n\".join(sorted(p for d in dirs for p in glob.glob(d+\"/*.ips*\"))))'"
    )
    res = _pad_ssh(cmd, timeout=15.0)
    if res.returncode != 0:
        return None
    return {ln.strip() for ln in res.stdout.splitlines() if ln.strip()}


def verify_live_process(
    spec: CompanionSpec,
    *,
    baseline_ips: set[str] | None = None,
    expected_bytes: int | None = None,
    sudo_pw: str | None = None,
) -> dict:
    """Read-only verification of live process count, lsof binary path, binary size, and new .ips crashes."""
    bin_path = spec.remote_binary_path
    proc_cmd = build_verify_shell(spec, use_sudo_stdin=bool(sudo_pw))
    res = _pad_ssh(proc_cmd, stdin_text=sudo_pw if spec.needs_sudo else None, timeout=20.0)
    if res.returncode != 0:
        return {
            "ok": False,
            "error": f"ssh verify failed (rc={res.returncode}): {res.stderr.strip()}",
            "pids": [],
        }

    pids: list[int] = []
    remote_bytes: int | None = None
    for ln in res.stdout.splitlines():
        if ln.startswith("PIDS:"):
            for tok in ln[5:].split():
                if tok.isdigit():
                    pids.append(int(tok))
        elif ln.startswith("BYTES:"):
            tok = ln[6:].strip()
            if tok.isdigit():
                remote_bytes = int(tok)

    lsof_audit = parse_lsof_audit(res.stdout, bin_path)
    size_ok = (expected_bytes is None) or (remote_bytes == expected_bytes)

    new_ips: list[str] = []
    ips_check_ok = True
    if baseline_ips is not None:
        after_ips = snapshot_remote_ips()
        if after_ips is None:
            ips_check_ok = False
        else:
            new_ips = sorted(after_ips - baseline_ips)

    ok = (
        (len(pids) == 1 if spec.is_keepalive else len(pids) <= 1)
        and (lsof_audit["ok"] if pids else (not spec.is_keepalive))
        and size_ok
        and ips_check_ok
        and len(new_ips) == 0
    )
    return {
        "ok": ok,
        "process": spec.process_name,
        "pids": pids,
        "remote_bytes": remote_bytes,
        "expected_bytes": expected_bytes,
        "size_ok": size_ok,
        "lsof": lsof_audit,
        "ips_check_ok": ips_check_ok,
        "new_ips": new_ips,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("app", nargs="?", default=None, help="Companion app/daemon name (or omit with --list)")
    ap.add_argument("--list", action="store_true", help="List supported companion apps/daemons")
    ap.add_argument("--bundle", type=Path, default=None, help="Path to prebuilt local .app/.bundle directory or binary")
    ap.add_argument("--sudo-file", type=Path, default=None, help="Optional local file containing sudo password for system paths")
    ap.add_argument("--verify-only", action="store_true", help="Read-only live verification without deploying")
    ap.add_argument("--shot", action="store_true", help="Capture upright pad_ui.py screenshot after verify")
    ap.add_argument("--ui-cmd", default="", help="Optional post-deploy UI assertion command")
    ap.add_argument("--report-dir", type=Path, default=ROOT / "out/hot-deploy", help="Evidence output directory")
    ap.add_argument("--no-lease", action="store_true", help="Bypass device_lease.py lock")
    ap.add_argument("--dry-run", action="store_true", help="Print plan without modifying tablet")
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args()

    if args.list:
        if args.json:
            print(json.dumps({
                k: {
                    "artifact": v.artifact_name,
                    "process": v.process_name,
                    "remote_artifact_path": v.remote_artifact_path,
                    "remote_binary_path": v.remote_binary_path,
                    "build_script": v.build_script,
                    "needs_sudo": v.needs_sudo,
                    "chown_root": v.chown_root,
                    "keepalive": v.is_keepalive,
                }
                for k, v in sorted(COMPANIONS.items())
            }, indent=2))
        else:
            for k, v in sorted(COMPANIONS.items()):
                print(f"{k:16s} proc={v.process_name:16s} bin={v.remote_binary_path}")
        return 0

    if not args.app:
        ap.error("Specify a companion app name or pass --list")

    spec = resolve_companion(args.app)
    remote_tar = f"/tmp/opd-hot-{spec.name}.tar.gz"
    swap_shell = build_atomic_swap_shell(spec, remote_tar, use_sudo_stdin=bool(args.sudo_file))

    if args.dry_run:
        plan = {
            "dry_run": True,
            "app": spec.name,
            "verify_only": args.verify_only,
            "bundle": str(args.bundle) if args.bundle else f"(build via {spec.build_script})",
            "remote_artifact_path": spec.remote_artifact_path,
            "expected_binary_path": spec.remote_binary_path,
            "swap_script": swap_shell,
            "verify_script": build_verify_shell(spec, use_sudo_stdin=bool(args.sudo_file)),
            "shot": args.shot,
            "ui_cmd": args.ui_cmd,
        }
        if args.json:
            print(json.dumps(plan, indent=2))
        else:
            print(f"=== hot_deploy.py DRY-RUN ({spec.name}) ===")
            print(f"  Mode   : {'verify-only (RO)' if args.verify_only else 'L-21 atomic swap-before-pkill'}")
            print(f"  Target : {spec.remote_artifact_path}")
            print(f"  Binary : {spec.remote_binary_path}")
            if not args.verify_only:
                print("  Remote swap script:")
                for ln in swap_shell.splitlines():
                    print(f"    {ln}")
        return 0

    lease_ctx = None
    if DeviceLease is not None and not args.no_lease and os.environ.get("OPD_LEASE_BYPASS") != "1":
        lease_ctx = DeviceLease(
            mode="exclusive-ui",
            owner=os.environ.get("OPD_LEASE_OWNER") or f"hot_deploy:{spec.name}",
            wait_sec=180.0,
            ttl_sec=180.0,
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
        args.report_dir.mkdir(parents=True, exist_ok=True)
        ts = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
        baseline_ips = snapshot_remote_ips()
        if baseline_ips is None:
            raise SystemExit("ERROR: failed to snapshot tablet DiagnosticReports (.ips) over SSH")
        expected_bytes: int | None = None
        sudo_pw = (args.sudo_file.read_text(encoding="utf-8").strip() + "\n") if args.sudo_file else None

        if not args.verify_only:
            bundle_path = args.bundle
            if bundle_path is None:
                raise SystemExit(
                    f"ERROR: pass --bundle /path/to/{spec.artifact_name} for non-interactive hot deploy "
                    f"(build locally with {spec.build_script} first)"
                )
            if spec.is_bundle and not bundle_path.is_dir():
                raise SystemExit(f"ERROR: bundle directory not found: {bundle_path}")
            if not spec.is_bundle and not bundle_path.is_file():
                raise SystemExit(f"ERROR: binary file not found: {bundle_path}")
            if bundle_path.name != spec.artifact_name:
                raise SystemExit(
                    f"ERROR: --bundle basename '{bundle_path.name}' must match expected '{spec.artifact_name}'"
                )

            local_bin = bundle_path / spec.binary_relpath if spec.binary_relpath else bundle_path
            if local_bin.is_file():
                expected_bytes = local_bin.stat().st_size

            with tempfile.TemporaryDirectory(prefix="opd-hot-") as td:
                tar_local = Path(td) / f"{spec.name}.tar.gz"
                tar_env = dict(os.environ)
                tar_env["COPYFILE_DISABLE"] = "1"
                subprocess.run(
                    ["tar", "-czf", str(tar_local), "-C", str(bundle_path.parent), bundle_path.name],
                    env=tar_env,
                    check=True,
                )
                scp_res = _pad_scp(tar_local, remote_tar)
                if scp_res.returncode != 0:
                    raise SystemExit(f"ERROR: scp failed: {scp_res.stderr.strip()}")

            swap_res = _pad_ssh(swap_shell, stdin_text=sudo_pw if spec.needs_sudo else None, timeout=45.0)
            if swap_res.returncode != 0:
                raise SystemExit(f"ERROR: atomic swap failed: {swap_res.stderr.strip()}")

        verify = verify_live_process(
            spec,
            baseline_ips=baseline_ips,
            expected_bytes=expected_bytes,
            sudo_pw=sudo_pw,
        )

        shot_path: str | None = None
        if args.shot:
            sp = args.report_dir / f"{spec.name}-{ts}.png"
            sres = subprocess.run(
                [sys.executable, str(ROOT / "scripts/pad_ui.py"), "shot", str(sp)],
                cwd=str(ROOT),
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=30.0,
            )
            if sres.returncode == 0 and sp.is_file():
                shot_path = str(sp)
            else:
                verify["ok"] = False
                verify["shot_error"] = sres.stderr.strip() or f"rc={sres.returncode}"

        ui_rc: int | None = None
        if args.ui_cmd:
            ures = subprocess.run(
                shlex.split(args.ui_cmd),
                cwd=str(ROOT),
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=120.0,
            )
            ui_rc = ures.returncode
            if ui_rc != 0:
                verify["ok"] = False
                verify["ui_error"] = ures.stderr.strip()[-400:]

        report = {
            "app": spec.name,
            "verify_only": args.verify_only,
            "ok": verify["ok"],
            "verify": verify,
            "screenshot": shot_path,
            "ui_rc": ui_rc,
            "timestamp": ts,
        }
        (args.report_dir / f"{spec.name}-{ts}.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

        if args.json:
            print(json.dumps(report, indent=2))
        else:
            status = "PASS" if report["ok"] else "FAIL"
            print(f"[hot_deploy] {spec.name}: {status} (pids={verify.get('pids')}, new_ips={len(verify.get('new_ips', []))})")
            if shot_path:
                print(f"  screenshot: {shot_path}")
        return 0 if report["ok"] else 4
    finally:
        if lease_ctx is not None:
            lease_ctx.__exit__(None, None, None)


if __name__ == "__main__":
    raise SystemExit(main())
