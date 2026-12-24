#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Companion kit freshness checker, incremental auto-repacker, and release guard.

Detects when any of the 5 open-source companion kits under `releases/companion/`
have drifted behind their `tools/tablet/` sources, shared kernel headers, or
bundled OTA helper scripts (via git history + working-tree state + SHA256SUMS),
and can automatically invoke `scripts/package_companions.sh` (plus
`prepare_runtime_inputs.py build-gpu-and-trust` when OPDCamera changes).

Usage:
  python3 scripts/companion_freshness.py check [--json]
  python3 scripts/companion_freshness.py sync [--all-if-stale] [--refresh-trust] [--if-developer-id] [--dry-run]
  python3 scripts/companion_freshness.py install-hook [--force]
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Sequence

KIT_SPECS: tuple[tuple[str, str, tuple[str, ...]], ...] = (
    (
        "touchcontrol",
        "companion/OPDTouchControl.app.tar.zst",
        (
            "tools/tablet/OPDTouchControl",
            "tools/tablet/OPDUpdater",
            "tools/tablet/OPDUnlock/OPDUnlockCore.h",
            "tools/tablet/OPDUnlock/OPDIdleDisplayPreferences.h",
            "tools/tablet/OPDUnlock/OPDIdleDisplayStatus.h",
            "scripts/ota_local_build.py",
            "scripts/firmware_pins.py",
            "scripts/prepare_esp_upgrade.py",
            "scripts/prepare_runtime_inputs.py",
            "board/opd2515/package/Opd2515TouchGesture.h",
            "board/opd2515/package/Opd2515KbdProto.h",
            "board/opd2515/package/Opd2515TelemetryProto.h",
            "board/opd2515/package/Opd2515IdleDisplayProto.h",
            "scripts/package_companions.sh",
        ),
    ),
    (
        "camera",
        "companion/OPDCamera-kit.tar.zst",
        (
            "tools/tablet/OPDCamera",
            "board/opd2515/package/Opd2515CameraProto.h",
            "scripts/package_companions.sh",
        ),
    ),
    (
        "unlock",
        "companion/OPDUnlock-kit.tar.zst",
        (
            "tools/tablet/OPDUnlock",
            "board/opd2515/package/Opd2515TouchGesture.h",
            "board/opd2515/package/Opd2515IdleDisplayProto.h",
            "scripts/package_companions.sh",
        ),
    ),
    (
        "hwcheck",
        "companion/opd-hw-check.tar.zst",
        (
            "tools/tablet/opd-hw-check.c",
            "board/opd2515/package/Opd2515TelemetryProto.h",
            "scripts/package_companions.sh",
        ),
    ),
    (
        "penbridge",
        "companion/OPDPenBridge-kit.tar.zst",
        (
            "tools/tablet/OPDPenBridge",
            "scripts/package_companions.sh",
        ),
    ),
)

_IGNORED_BASENAMES = {".DS_Store"}
_IGNORED_DIRNAMES = {"__pycache__", ".build", ".git"}

PRE_PUSH_HOOK_MARKER = "# opd2515-companion-freshness-hook"
PRE_PUSH_HOOK_SNIPPET = f"""{PRE_PUSH_HOOK_MARKER}
# Block pushing release tags (v*) when releases/companion/ is stale vs tools/tablet/.
if [[ "${{OPD_ALLOW_STALE_COMPANIONS:-0}}" != "1" ]]; then
  _opd_pushing_release_tag=0
  while read -r _local_ref _local_sha _remote_ref _remote_sha; do
    if [[ "${{_remote_ref:-}}" == refs/tags/v* && "${{_local_sha:-}}" != "0000000000000000000000000000000000000000" ]]; then
      _opd_pushing_release_tag=1
      break
    fi
  done
  if [[ "$_opd_pushing_release_tag" -eq 1 ]]; then
    _opd_root="$(git rev-parse --show-toplevel 2>/dev/null || pwd)"
    if [[ -f "$_opd_root/scripts/companion_freshness.py" ]]; then
      if ! python3 "$_opd_root/scripts/companion_freshness.py" check; then
        echo "ERROR: Refusing to push release tag (v*) with stale companion kits." >&2
        echo "       Run: bash scripts/package_companions.sh (then commit releases/) or set OPD_ALLOW_STALE_COMPANIONS=1 to override." >&2
        exit 1
      fi
    fi
  fi
fi
"""


@dataclass
class KitStatus:
    kit: str
    archive_rel: str
    stale: bool
    reason: str
    commits_ahead: int = 0
    last_packaged_commit: str = ""
    latest_source_commit: str = ""


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _parse_sha256sums(sums_path: Path) -> dict[str, str]:
    sums: dict[str, str] = {}
    if not sums_path.is_file():
        return sums
    for raw in sums_path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split(None, 1)
        if len(parts) == 2 and len(parts[0]) == 64:
            sums[parts[1].strip()] = parts[0].lower()
    return sums


def _run_git(repo_root: Path, args: Sequence[str]) -> subprocess.CompletedProcess[str] | None:
    try:
        return subprocess.run(
            ["git", "-C", str(repo_root), *args],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=10,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return None


def _is_git_repo(repo_root: Path) -> bool:
    r = _run_git(repo_root, ["rev-parse", "--is-inside-work-tree"])
    return r is not None and r.returncode == 0 and r.stdout.strip() == "true"


def _iter_source_files(repo_root: Path, rel_paths: Sequence[str]) -> list[Path]:
    files: list[Path] = []
    for rel in rel_paths:
        p = repo_root / rel
        if p.is_file():
            if p.name not in _IGNORED_BASENAMES:
                files.append(p)
        elif p.is_dir():
            for root, dirs, names in os.walk(p):
                dirs[:] = [d for d in dirs if d not in _IGNORED_DIRNAMES]
                for name in names:
                    if name in _IGNORED_BASENAMES:
                        continue
                    files.append(Path(root) / name)
    return files


def _max_mtime_ns(paths: Sequence[Path]) -> int:
    best = 0
    for p in paths:
        try:
            mt = p.stat().st_mtime_ns
            if mt > best:
                best = mt
        except OSError:
            continue
    return best


def _dirty_paths(repo_root: Path, rel_paths: Sequence[str]) -> list[str]:
    if not rel_paths:
        return []
    r = _run_git(repo_root, ["status", "--porcelain", "--", *rel_paths])
    if r is None or r.returncode != 0:
        return []
    dirty: list[str] = []
    for raw in r.stdout.splitlines():
        if len(raw) < 4:
            continue
        path_part = raw[3:].strip()
        if " -> " in path_part:
            path_part = path_part.split(" -> ", 1)[1].strip()
        parts = Path(path_part).parts
        if any(seg in _IGNORED_DIRNAMES or seg in _IGNORED_BASENAMES for seg in parts):
            continue
        dirty.append(path_part)
    return dirty


def check_companions(repo_root: Path, only_kits: set[str] | None = None) -> list[KitStatus]:
    """Return freshness status for all (or selected) companion kits."""
    releases_dir = repo_root / "releases"
    sums_map = _parse_sha256sums(releases_dir / "SHA256SUMS.txt")
    in_git = _is_git_repo(repo_root)
    results: list[KitStatus] = []

    for kit, archive_rel, src_rels in KIT_SPECS:
        if only_kits is not None and kit not in only_kits:
            continue
        archive_path = releases_dir / archive_rel
        rel_from_repo = f"releases/{archive_rel}"
        if not archive_path.is_file():
            results.append(KitStatus(kit, archive_rel, True, f"missing {rel_from_repo}"))
            continue

        expected_sha = sums_map.get(archive_rel)
        actual_sha = _sha256_file(archive_path)
        if not expected_sha:
            results.append(KitStatus(kit, archive_rel, True, f"missing entry in releases/SHA256SUMS.txt"))
            continue
        if actual_sha != expected_sha:
            results.append(KitStatus(kit, archive_rel, True, "SHA-256 mismatch vs releases/SHA256SUMS.txt"))
            continue

        src_files = _iter_source_files(repo_root, src_rels)
        archive_mtime = archive_path.stat().st_mtime_ns
        max_src_mtime = _max_mtime_ns(src_files)

        if not in_git:
            if max_src_mtime > archive_mtime:
                results.append(KitStatus(kit, archive_rel, True, "source files newer than archive"))
            else:
                results.append(KitStatus(kit, archive_rel, False, "up-to-date (mtime + SHA-256)"))
            continue

        archive_dirty = bool(_dirty_paths(repo_root, [rel_from_repo]))
        dirty_srcs = _dirty_paths(repo_root, src_rels)

        if archive_dirty:
            if dirty_srcs:
                dirty_src_mtime = _max_mtime_ns([repo_root / p for p in dirty_srcs if (repo_root / p).is_file()])
                if dirty_src_mtime > archive_mtime:
                    results.append(
                        KitStatus(kit, archive_rel, True, f"dirty source newer than local repack ({dirty_srcs[0]})")
                    )
                    continue
            if max_src_mtime > archive_mtime:
                results.append(KitStatus(kit, archive_rel, True, "source file newer than local repack"))
                continue
            results.append(KitStatus(kit, archive_rel, False, "freshly rebuilt in working tree (uncommitted)"))
            continue

        if dirty_srcs:
            results.append(
                KitStatus(kit, archive_rel, True, f"uncommitted source changes ({dirty_srcs[0]})")
            )
            continue

        r_pkg = _run_git(repo_root, ["log", "-n", "1", "--format=%H", "--", rel_from_repo])
        last_pkg = r_pkg.stdout.strip() if (r_pkg and r_pkg.returncode == 0) else ""
        if not last_pkg:
            if max_src_mtime > archive_mtime:
                results.append(KitStatus(kit, archive_rel, True, "untracked archive older than sources"))
            else:
                results.append(KitStatus(kit, archive_rel, False, "up-to-date (untracked archive)"))
            continue

        r_cnt = _run_git(repo_root, ["rev-list", "--count", f"{last_pkg}..HEAD", "--", *src_rels])
        commits_ahead = int(r_cnt.stdout.strip()) if (r_cnt and r_cnt.returncode == 0 and r_cnt.stdout.strip().isdigit()) else 0
        if commits_ahead > 0:
            r_latest = _run_git(repo_root, ["log", "-n", "1", "--format=%h", f"{last_pkg}..HEAD", "--", *src_rels])
            latest_sha = r_latest.stdout.strip() if (r_latest and r_latest.returncode == 0) else ""
            results.append(
                KitStatus(
                    kit=kit,
                    archive_rel=archive_rel,
                    stale=True,
                    reason=f"{commits_ahead} commit(s) since last repack {last_pkg[:7]} (latest {latest_sha or 'HEAD'})",
                    commits_ahead=commits_ahead,
                    last_packaged_commit=last_pkg[:7],
                    latest_source_commit=latest_sha,
                )
            )
        else:
            results.append(
                KitStatus(
                    kit=kit,
                    archive_rel=archive_rel,
                    stale=False,
                    reason=f"up-to-date (packaged at {last_pkg[:7]})",
                    commits_ahead=0,
                    last_packaged_commit=last_pkg[:7],
                )
            )

    return results


def has_developer_id_identity() -> bool:
    """Return True when this macOS host has a Developer ID Application signing identity."""
    env_id = os.environ.get("OPD_CODESIGN_ID", "").strip()
    if env_id.startswith("Developer ID Application:"):
        return True
    if sys.platform != "darwin":
        return False
    try:
        r = subprocess.run(
            ["security", "find-identity", "-v", "-p", "codesigning"],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=10,
            check=False,
        )
        return r.returncode == 0 and "Developer ID Application:" in r.stdout
    except (OSError, subprocess.SubprocessError):
        return False


def sync_companions(
    repo_root: Path,
    *,
    all_if_stale: bool = False,
    refresh_trust: bool = False,
    if_developer_id: bool = False,
    dry_run: bool = False,
    only_kits: set[str] | None = None,
) -> int:
    """Check freshness and automatically repack stale companion kits."""
    statuses = check_companions(repo_root, only_kits=only_kits)
    stale = [s for s in statuses if s.stale]
    if not stale:
        print("OK: All checked companion kits are up-to-date; skipping package_companions.sh.")
        return 0

    stale_names = [s.kit for s in stale]
    print(f"==> Companion kits out of date ({len(stale)}): {', '.join(stale_names)}")
    for s in stale:
        print(f"    - {s.kit}: {s.reason}")

    if if_developer_id and os.environ.get("OPD_AUTO_SYNC_COMPANIONS", "0") != "1":
        if not has_developer_id_identity():
            print(
                "    NOTE: No Developer ID Application certificate in local keychain; "
                "skipping automatic repack of tracked releases/companion/ archives "
                "(set OPD_AUTO_SYNC_COMPANIONS=1 to force local repack)."
            )
            return 0

    pkg_cmd = ["bash", str(repo_root / "scripts/package_companions.sh")]
    if not all_if_stale:
        pkg_cmd.extend(["--only", ",".join(stale_names)])

    if dry_run:
        print(f"[dry-run] Would run: {' '.join(pkg_cmd)}")
    else:
        print(f"==> Auto-repackaging companion kits: {' '.join(pkg_cmd)}")
        r = subprocess.run(pkg_cmd, cwd=repo_root, check=False)
        if r.returncode != 0:
            print(f"ERROR: package_companions.sh failed with exit code {r.returncode}", file=sys.stderr)
            return r.returncode

    camera_rebuilt = all_if_stale or ("camera" in stale_names)
    if refresh_trust and camera_rebuilt:
        prep_script = repo_root / "scripts/prepare_runtime_inputs.py"
        inputs_dir = repo_root / "inputs"
        if prep_script.is_file() and inputs_dir.is_dir():
            trust_cmd = [sys.executable, str(prep_script), "build-gpu-and-trust"]
            if dry_run:
                print(f"[dry-run] Would run: {' '.join(trust_cmd)}")
            else:
                print(f"==> OPDCamera updated; refreshing owner trustcache: {' '.join(trust_cmd)}")
                r2 = subprocess.run(trust_cmd, cwd=repo_root, check=False)
                if r2.returncode != 0:
                    print(
                        f"ERROR: prepare_runtime_inputs.py build-gpu-and-trust failed (exit {r2.returncode})",
                        file=sys.stderr,
                    )
                    return r2.returncode
        else:
            print("    NOTE: inputs/ not present; skipping automatic build-gpu-and-trust refresh.")

    return 0


def install_pre_push_hook(repo_root: Path, *, force: bool = False) -> int:
    """Install a local git pre-push hook guarding v* release tags against stale companion kits."""
    r = _run_git(repo_root, ["rev-parse", "--git-path", "hooks/pre-push"])
    if r is None or r.returncode != 0 or not r.stdout.strip():
        print("ERROR: Not inside a git repository; cannot locate hooks/pre-push.", file=sys.stderr)
        return 1
    hook_path = Path(r.stdout.strip())
    if not hook_path.is_absolute():
        hook_path = repo_root / hook_path
    hook_path.parent.mkdir(parents=True, exist_ok=True)

    if hook_path.exists():
        existing = hook_path.read_text(encoding="utf-8", errors="replace")
        if PRE_PUSH_HOOK_MARKER in existing and not force:
            print(f"OK: Companion freshness pre-push hook already installed at {hook_path}")
            return 0
        if PRE_PUSH_HOOK_MARKER not in existing:
            if not force:
                new_content = existing.rstrip() + "\n\n" + PRE_PUSH_HOOK_SNIPPET
                hook_path.write_text(new_content, encoding="utf-8")
                hook_path.chmod(0o755)
                print(f"OK: Appended companion freshness guard to existing {hook_path}")
                return 0

    hook_path.write_text("#!/usr/bin/env bash\nset -euo pipefail\n\n" + PRE_PUSH_HOOK_SNIPPET, encoding="utf-8")
    hook_path.chmod(0o755)
    print(f"OK: Installed companion freshness pre-push hook at {hook_path}")
    return 0


def _parse_only(raw: str | None) -> set[str] | None:
    if not raw or raw == "all":
        return None
    valid = {k for k, _, _ in KIT_SPECS}
    selected = {item.strip() for item in raw.split(",") if item.strip()}
    unknown = selected - valid
    if unknown:
        raise SystemExit(f"ERROR: Unknown kit(s): {', '.join(sorted(unknown))} (valid: {', '.join(sorted(valid))})")
    return selected


def main(argv: Sequence[str] | None = None) -> int:
    repo_root = Path(__file__).resolve().parent.parent
    ap = argparse.ArgumentParser(description="Check & auto-sync OPD2515 open-source companion kits.")
    ap.add_argument("--repo-root", type=Path, default=repo_root, help="Repository root override")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_check = sub.add_parser("check", help="Check whether releases/companion/ kits match latest sources")
    p_check.add_argument("--only", default="all", help="Comma-separated kit names or 'all'")
    p_check.add_argument("--json", action="store_true", help="Emit machine-readable JSON")

    p_sync = sub.add_parser("sync", help="Automatically repack stale companion kits")
    p_sync.add_argument("--only", default="all", help="Comma-separated kit names or 'all'")
    p_sync.add_argument("--all-if-stale", action="store_true", help="Repack all 5 kits whenever any kit is stale")
    p_sync.add_argument(
        "--refresh-trust",
        action="store_true",
        help="Also run prepare_runtime_inputs.py build-gpu-and-trust if OPDCamera was rebuilt",
    )
    p_sync.add_argument(
        "--if-developer-id",
        action="store_true",
        help="Auto-repack only when a Developer ID Application cert is present (or OPD_AUTO_SYNC_COMPANIONS=1)",
    )
    p_sync.add_argument("--dry-run", action="store_true", help="Print actions without executing")

    p_hook = sub.add_parser("install-hook", help="Install local git pre-push guard for v* release tags")
    p_hook.add_argument("--force", action="store_true", help="Overwrite existing hook file")

    args = ap.parse_args(argv)
    root = args.repo_root.resolve()

    if args.cmd == "check":
        only_kits = _parse_only(args.only)
        statuses = check_companions(root, only_kits=only_kits)
        stale = [s for s in statuses if s.stale]
        if args.json:
            print(
                json.dumps(
                    {
                        "all_fresh": not stale,
                        "stale_kits": [s.kit for s in stale],
                        "kits": [asdict(s) for s in statuses],
                    },
                    indent=2,
                    ensure_ascii=False,
                )
            )
        else:
            for s in statuses:
                tag = "STALE" if s.stale else "FRESH"
                print(f"  [{tag:5s}] {s.kit:12s} {s.archive_rel:40s} — {s.reason}")
            if stale:
                print(
                    f"STALE: {len(stale)} companion kit(s) need repack: "
                    f"bash scripts/package_companions.sh --only {','.join(s.kit for s in stale)}"
                )
            else:
                print("OK: All companion kits are fresh and verified.")
        return 1 if stale else 0

    if args.cmd == "sync":
        only_kits = _parse_only(args.only)
        return sync_companions(
            root,
            all_if_stale=args.all_if_stale,
            refresh_trust=args.refresh_trust,
            if_developer_id=args.if_developer_id,
            dry_run=args.dry_run,
            only_kits=only_kits,
        )

    if args.cmd == "install-hook":
        return install_pre_push_hook(root, force=args.force)

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
