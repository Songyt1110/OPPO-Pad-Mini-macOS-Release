#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Host unit tests for scripts/companion_freshness.py and OTA release freshness gates."""
from __future__ import annotations

import hashlib
import os
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import companion_freshness as cf  # noqa: E402


class CompanionFreshnessTests(unittest.TestCase):
    def setUp(self):
        td = tempfile.TemporaryDirectory(prefix="opd-comp-fresh-")
        self.addCleanup(td.cleanup)
        self.repo = Path(td.name)
        self._git("init", "-q")
        self._git("config", "user.name", "Test Maintainer")
        self._git("config", "user.email", "test@example.com")

        # Seed representative source files for all 5 kits.
        self._write("tools/tablet/OPDTouchControl/App.swift", "// app v1\n")
        self._write("tools/tablet/OPDUpdater/main.swift", "// updater v1\n")
        self._write("tools/tablet/OPDCamera/Cam.mm", "// cam v1\n")
        self._write("tools/tablet/OPDUnlock/OPDUnlockCore.h", "// unlock v1\n")
        self._write("tools/tablet/opd-hw-check.c", "// hwcheck v1\n")
        self._write("tools/tablet/OPDPenBridge/Pen.swift", "// pen v1\n")
        self._write("board/opd2515/package/Opd2515CameraProto.h", "// cam proto v1\n")
        self._write("board/opd2515/package/Opd2515TelemetryProto.h", "// telem proto v1\n")

        # Synthetic package_companions.sh that updates requested kits + SHA256SUMS.txt and records invocations.
        self._write(
            "scripts/package_companions.sh",
            """#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
echo "PACK:$*" >> "$REPO_ROOT/.pack_log"
ONLY="all"
if [[ "${1:-}" == "--only" ]]; then
  ONLY="${2:-all}"
fi
python3 - "$REPO_ROOT" "$ONLY" <<'PY'
import hashlib, sys, time
from pathlib import Path
root = Path(sys.argv[1])
only = sys.argv[2]
mapping = {
    "touchcontrol": "companion/OPDTouchControl.app.tar.zst",
    "camera": "companion/OPDCamera-kit.tar.zst",
    "unlock": "companion/OPDUnlock-kit.tar.zst",
    "hwcheck": "companion/opd-hw-check.tar.zst",
    "penbridge": "companion/OPDPenBridge-kit.tar.zst",
}
selected = set(mapping) if only == "all" else set(only.split(","))
now_ns = time.time_ns() + 1_000_000_000
for k in selected:
    p = root / "releases" / mapping[k]
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_bytes(f"rebuilt-{k}-{now_ns}\\n".encode())
    os_utime = (now_ns, now_ns)
    import os
    os.utime(p, ns=os_utime)
lines = []
for rel in mapping.values():
    p = root / "releases" / rel
    h = hashlib.sha256(p.read_bytes()).hexdigest()
    lines.append(f"{h}  {rel}\\n")
(root / "releases/SHA256SUMS.txt").write_text("".join(lines), encoding="utf-8")
PY
""",
            executable=True,
        )
        self._write(
            "scripts/prepare_runtime_inputs.py",
            """#!/usr/bin/env python3
import sys
from pathlib import Path
root = Path(__file__).resolve().parent.parent
with (root / ".trust_log").open("a", encoding="utf-8") as f:
    f.write(" ".join(sys.argv[1:]) + "\\n")
""",
            executable=True,
        )
        self._write(
            "scripts/companion_freshness.py",
            (ROOT / "scripts/companion_freshness.py").read_text(encoding="utf-8"),
            executable=True,
        )

        # Create initial packaged archives & checksums, then commit everything as baseline.
        self._seed_fresh_archives()
        self._git("add", "-A")
        self._git("commit", "-q", "-m", "baseline")

    def _git(self, *args: str) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            ["git", "-C", str(self.repo), *args],
            capture_output=True,
            text=True,
            check=True,
        )

    def _write(self, rel: str, text: str, *, executable: bool = False) -> Path:
        p = self.repo / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text, encoding="utf-8")
        if executable:
            p.chmod(0o755)
        return p

    def _seed_fresh_archives(self) -> None:
        lines = []
        for kit, archive_rel, _ in cf.KIT_SPECS:
            p = self.repo / "releases" / archive_rel
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_bytes(f"initial-{kit}\n".encode())
            h = hashlib.sha256(p.read_bytes()).hexdigest()
            lines.append(f"{h}  {archive_rel}\n")
        (self.repo / "releases/SHA256SUMS.txt").write_text("".join(lines), encoding="utf-8")

    def test_baseline_all_fresh(self):
        statuses = cf.check_companions(self.repo)
        self.assertEqual(len(statuses), 5)
        self.assertEqual([s.kit for s in statuses if s.stale], [])

    def test_committed_source_change_marks_only_affected_kit_stale(self):
        self._write("tools/tablet/OPDTouchControl/App.swift", "// app v2\n")
        self._git("add", "tools/tablet/OPDTouchControl/App.swift")
        self._git("commit", "-q", "-m", "feat: update touchcontrol")

        statuses = {s.kit: s for s in cf.check_companions(self.repo)}
        self.assertTrue(statuses["touchcontrol"].stale)
        self.assertEqual(statuses["touchcontrol"].commits_ahead, 1)
        for other in ("camera", "unlock", "hwcheck", "penbridge"):
            self.assertFalse(statuses[other].stale, f"{other} should remain fresh")

    def test_shared_camera_header_triggers_repack_and_trust_refresh_idempotently(self):
        (self.repo / "inputs").mkdir()
        self._write("board/opd2515/package/Opd2515CameraProto.h", "// cam proto v2\n")

        statuses = {s.kit: s for s in cf.check_companions(self.repo)}
        self.assertTrue(statuses["camera"].stale)
        self.assertFalse(statuses["touchcontrol"].stale)

        rc = cf.sync_companions(self.repo, all_if_stale=False, refresh_trust=True)
        self.assertEqual(rc, 0)
        self.assertEqual((self.repo / ".pack_log").read_text().strip(), "PACK:--only camera")
        self.assertEqual((self.repo / ".trust_log").read_text().strip(), "build-gpu-and-trust")

        # Immediately re-checking before committing must see the local rebuild as fresh (idempotent).
        statuses_after = {s.kit: s for s in cf.check_companions(self.repo)}
        self.assertFalse(statuses_after["camera"].stale, statuses_after["camera"].reason)

        # Editing the source again AFTER local repack must flip it back to stale.
        p = self._write("board/opd2515/package/Opd2515CameraProto.h", "// cam proto v3\n")
        future_ns = time.time_ns() + 5_000_000_000
        os.utime(p, ns=(future_ns, future_ns))
        statuses_redirty = {s.kit: s for s in cf.check_companions(self.repo)}
        self.assertTrue(statuses_redirty["camera"].stale)

    def test_non_camera_sync_does_not_refresh_trustcache(self):
        (self.repo / "inputs").mkdir()
        self._write("tools/tablet/opd-hw-check.c", "// hwcheck v2\n")
        rc = cf.sync_companions(self.repo, all_if_stale=False, refresh_trust=True)
        self.assertEqual(rc, 0)
        self.assertEqual((self.repo / ".pack_log").read_text().strip(), "PACK:--only hwcheck")
        self.assertFalse((self.repo / ".trust_log").exists())

    def test_sha256_mismatch_detected_as_stale(self):
        p = self.repo / "releases/companion/OPDUnlock-kit.tar.zst"
        p.write_bytes(b"corrupted-archive\n")
        statuses = {s.kit: s for s in cf.check_companions(self.repo)}
        self.assertTrue(statuses["unlock"].stale)
        self.assertIn("SHA-256 mismatch", statuses["unlock"].reason)

    def test_if_developer_id_skips_when_absent_and_runs_when_forced(self):
        self._write("tools/tablet/OPDPenBridge/Pen.swift", "// pen v2\n")
        with mock.patch.object(cf, "has_developer_id_identity", return_value=False):
            with mock.patch.dict(os.environ, {"OPD_AUTO_SYNC_COMPANIONS": "0"}, clear=False):
                rc = cf.sync_companions(self.repo, if_developer_id=True)
                self.assertEqual(rc, 0)
                self.assertFalse((self.repo / ".pack_log").exists())
            with mock.patch.dict(os.environ, {"OPD_AUTO_SYNC_COMPANIONS": "1"}, clear=False):
                rc = cf.sync_companions(self.repo, if_developer_id=True)
                self.assertEqual(rc, 0)
                self.assertEqual((self.repo / ".pack_log").read_text().strip(), "PACK:--only penbridge")

    def test_pre_push_hook_blocks_stale_release_tag_only(self):
        rc = cf.install_pre_push_hook(self.repo)
        self.assertEqual(rc, 0)
        hook = self.repo / ".git/hooks/pre-push"
        self.assertTrue(hook.is_file())
        self.assertTrue(os.access(hook, os.X_OK))

        # Make touchcontrol stale.
        self._write("tools/tablet/OPDTouchControl/App.swift", "// app v2\n")
        self._git("add", "tools/tablet/OPDTouchControl/App.swift")
        self._git("commit", "-q", "-m", "update touchcontrol")
        head = self._git("rev-parse", "HEAD").stdout.strip()

        # Pushing normal branch main is allowed even when stale.
        r_branch = subprocess.run(
            [str(hook)],
            cwd=self.repo,
            input=f"refs/heads/main {head} refs/heads/main {'0'*40}\n",
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(r_branch.returncode, 0, r_branch.stderr)

        # Pushing v* release tag is blocked when stale.
        r_tag = subprocess.run(
            [str(hook)],
            cwd=self.repo,
            input=f"refs/tags/v0.5.3 {head} refs/tags/v0.5.3 {'0'*40}\n",
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertNotEqual(r_tag.returncode, 0)
        self.assertIn("stale companion kits", r_tag.stderr)

        # Override via OPD_ALLOW_STALE_COMPANIONS=1 works.
        r_override = subprocess.run(
            [str(hook)],
            cwd=self.repo,
            env={**os.environ, "OPD_ALLOW_STALE_COMPANIONS": "1"},
            input=f"refs/tags/v0.5.3 {head} refs/tags/v0.5.3 {'0'*40}\n",
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(r_override.returncode, 0, r_override.stderr)

        # After syncing, pushing v* release tag passes.
        self.assertEqual(cf.sync_companions(self.repo), 0)
        r_tag_ok = subprocess.run(
            [str(hook)],
            cwd=self.repo,
            input=f"refs/tags/v0.5.3 {head} refs/tags/v0.5.3 {'0'*40}\n",
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(r_tag_ok.returncode, 0, r_tag_ok.stderr)

    def test_build_ota_manifest_freshness_gate_and_auto_repack(self):
        # Copy real build_ota_manifest.py + minimal deps into synthetic repo.
        self._write(
            "scripts/build_ota_manifest.py",
            (ROOT / "scripts/build_ota_manifest.py").read_text(encoding="utf-8"),
        )
        self._write(
            "scripts/prepare_esp_upgrade.py",
            (ROOT / "scripts/prepare_esp_upgrade.py").read_text(encoding="utf-8"),
        )
        self._write("LICENSE", "BSD-2-Clause-Patent\n")
        self._write("THIRD_PARTY_NOTICES.md", "Notices\n")
        # Override prepare_runtime_inputs.py to also export PINNED_ROOT_CONTENT_SHA256 for build_ota_manifest import.
        self._write(
            "scripts/prepare_runtime_inputs.py",
            'PINNED_ROOT_CONTENT_SHA256 = "0" * 64\n'
            'def compute_root_content_sha256_from_bundle(_b): return PINNED_ROOT_CONTENT_SHA256\n',
        )
        self._git("add", "-A")
        self._git("commit", "-q", "-m", "add ota scripts")

        # Make touchcontrol stale.
        self._write("tools/tablet/OPDTouchControl/App.swift", "// app v3\n")
        self._git("add", "tools/tablet/OPDTouchControl/App.swift")
        self._git("commit", "-q", "-m", "touchcontrol change")

        key_path = self.repo / ".test.ed25519.key"
        key_path.write_text("11" * 32 + "\n", encoding="utf-8")
        out_dir = self.repo / "ota-out"
        comp_spec = f"touchcontrol:org.unixnu.opd-touch-ui:/Applications:{self.repo / 'releases/companion/OPDTouchControl.app.tar.zst'}"
        base_cmd = [
            sys.executable,
            str(self.repo / "scripts/build_ota_manifest.py"),
            "--mode", "oss-only",
            "--release", "v0.5.3",
            "--key", str(key_path),
            "--companion", comp_spec,
            "--out", str(out_dir),
        ]

        # 1. Default refuses stale companion archive from releases/companion/.
        r_refuse = subprocess.run(base_cmd, cwd=self.repo, capture_output=True, text=True, check=False)
        self.assertEqual(r_refuse.returncode, 2, r_refuse.stdout + r_refuse.stderr)
        self.assertIn("stale companion kit", r_refuse.stderr)

        # 2. --allow-stale-companions bypasses the gate without repacking.
        r_allow = subprocess.run(base_cmd + ["--allow-stale-companions"], cwd=self.repo, capture_output=True, text=True, check=False)
        self.assertEqual(r_allow.returncode, 0, r_allow.stdout + r_allow.stderr)
        self.assertFalse((self.repo / ".pack_log").exists())

        # 3. --auto-repack-companions automatically invokes full package_companions.sh and succeeds.
        r_auto = subprocess.run(base_cmd + ["--auto-repack-companions"], cwd=self.repo, capture_output=True, text=True, check=False)
        self.assertEqual(r_auto.returncode, 0, r_auto.stdout + r_auto.stderr)
        self.assertEqual((self.repo / ".pack_log").read_text().strip(), "PACK:")
        self.assertTrue((out_dir / "manifest.json").is_file())


if __name__ == "__main__":
    unittest.main()
