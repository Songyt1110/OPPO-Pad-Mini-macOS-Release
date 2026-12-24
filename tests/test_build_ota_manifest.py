#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Host-only tests for compliant source-build OTA release snapshots."""
from __future__ import annotations

import json
import os
import subprocess
import sys
import tarfile
import tempfile
import unittest
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import build_ota_manifest as bom


class SourceArchiveTests(unittest.TestCase):
    def setUp(self) -> None:
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.repo = self.root / "repo"
        self.repo.mkdir()
        self.git("init", "-q")
        self.git("config", "user.name", "Synthetic test")
        self.git("config", "user.email", "test@example.invalid")
        self.git("config", "core.autocrlf", "false")
        self.write("LICENSE", "committed license\n")
        self.write("NOTICE", "committed notice\n")
        self.write("THIRD_PARTY_NOTICES.md", "committed notices\n")
        self.write("scripts/setup_build.sh", 'UNIXNU_COMMIT="aaaaaaaa"\n')
        self.write("board/opd2515/board.toml", "committed board\n")
        self.write("scripts/deleted.py", "# committed script\n")
        self.write("releases/efi/LICENSE", "committed EFI license\n")
        self.write("releases/excluded.txt", "excluded\n")
        self.write("assets/screenshots/excluded.txt", "excluded\n")
        self.git("add", ".")
        self.git("commit", "-qm", "Synthetic source tree")
        self.revision = self.git("rev-parse", "HEAD").strip()

    def git(self, *args: str) -> str:
        return subprocess.check_output(["git", "-C", str(self.repo), *args], text=True)

    def write(self, relative: str, content: str) -> None:
        target = self.repo / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(content, encoding="utf-8", newline="\n")

    def read_archive(self, archive: Path) -> dict[str, bytes]:
        with tarfile.open(archive, "r:gz") as tf:
            return {member.name: tf.extractfile(member).read()
                    for member in tf.getmembers() if member.isfile()}

    def test_archive_comes_from_head_even_with_dirty_index_and_worktree(self) -> None:
        self.write("board/opd2515/board.toml", "unreviewed board change\n")
        self.git("add", "board/opd2515/board.toml")
        self.write("scripts/local_only.py", "# uncommitted local source\n")
        self.git("add", "scripts/local_only.py")
        (self.repo / "scripts/deleted.py").unlink()
        self.write("untracked.py", "# untracked\n")

        archive = self.root / "source.tar.gz"
        size, digest = bom.pack_compliant_source_tarball(self.repo, archive)
        contents = self.read_archive(archive)
        self.assertEqual(contents["board/opd2515/board.toml"], b"committed board\n")
        self.assertEqual(contents["scripts/deleted.py"], b"# committed script\n")
        self.assertNotIn("scripts/local_only.py", contents)
        self.assertNotIn("untracked.py", contents)
        self.assertNotIn("releases/excluded.txt", contents)
        self.assertNotIn("assets/screenshots/excluded.txt", contents)
        self.assertEqual(size, archive.stat().st_size)
        self.assertEqual(digest, bom.sha256_file(archive))

    def test_manifest_pins_and_notices_use_the_same_commit_as_archive(self) -> None:
        self.write("scripts/setup_build.sh", 'UNIXNU_COMMIT="bbbbbbbb"\n')
        self.write("LICENSE", "uncommitted license\n")
        self.write("releases/efi/LICENSE", "uncommitted EFI license\n")
        key = self.root / "test.key"
        key.write_bytes(b"t" * 32)
        out = self.root / "release"
        with patch.object(bom, "ed25519_sign_and_pubkey", return_value=(b"s" * 64, b"p" * 32)) as sign:
            manifest_path, _, _ = bom.build_compliant_ota_release(
                mode="source-build", repo_root=self.repo, out_dir=out,
                release="v1.2.3", channel="stable", git_sha=self.revision[:8],
                abi_epoch=1, breaking_level="none", min_updater_version="",
                min_efi_version="", required_vroot_sha256="", required_firmware=[],
                changelog_md="", unixnu_efi=None, darwinboot_efi=None,
                companions=[], signing_key_path=key,
            )
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        source = manifest["source_build"]
        archive = out / source["source_tarball_asset"]
        contents = self.read_archive(archive)
        self.assertEqual(source["commit"], self.revision)
        self.assertEqual(source["unixnu_commit"], "aaaaaaaa")
        self.assertEqual(contents["scripts/setup_build.sh"], b'UNIXNU_COMMIT="aaaaaaaa"\n')
        self.assertEqual(contents["LICENSE"], b"committed license\n")
        self.assertEqual((out / "LICENSE").read_bytes(), contents["LICENSE"])
        self.assertEqual((out / "EFI-LICENSE.txt").read_bytes(), b"committed EFI license\n")
        self.assertEqual(source["source_tarball_size"], archive.stat().st_size)
        self.assertEqual(source["source_tarball_sha256"], bom.sha256_file(archive))
        self.assertEqual(sign.call_args.args[0], manifest_path.read_bytes())

    def test_relative_output_uses_caller_directory(self) -> None:
        caller = self.root / "caller"
        (caller / "out").mkdir(parents=True)
        temp_directory = tempfile.TemporaryDirectory

        @contextmanager
        def legacy_temp_directory(*args, **kwargs):
            # Python <3.12 could return a relative temp path for a relative dir.
            with temp_directory(*args, **kwargs) as td:
                directory = kwargs.get("dir")
                yield os.path.relpath(td) if directory is not None and not Path(directory).is_absolute() else td

        cwd = Path.cwd()
        try:
            os.chdir(caller)
            with patch.object(bom.tempfile, "TemporaryDirectory", side_effect=legacy_temp_directory):
                bom.pack_compliant_source_tarball(self.repo, Path("out/source.tar.gz"))
        finally:
            os.chdir(cwd)
        self.assertIn("LICENSE", self.read_archive(caller / "out/source.tar.gz"))
        self.assertFalse((self.repo / "out").exists())

    def test_committed_forbidden_blob_still_rejected(self) -> None:
        # Synthetic bytes in a temporary repo only; no firmware is used.
        self.write("board/opd2515/forbidden.mbn", "synthetic fixture\n")
        self.git("add", ".")
        self.git("commit", "-qm", "Synthetic forbidden path")
        with self.assertRaisesRegex(RuntimeError, "Forbidden binary extension"):
            bom.pack_compliant_source_tarball(self.repo, self.root / "source.tar.gz")


if __name__ == "__main__":
    unittest.main()
