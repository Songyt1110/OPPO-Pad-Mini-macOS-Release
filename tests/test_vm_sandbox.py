#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Host unit tests for scripts/vm_sandbox.py."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import vm_sandbox as vs


class VmSandboxTests(unittest.TestCase):
    def test_snap_name_sanitization(self) -> None:
        self.assertEqual(vs.snap_vm_name("opd2515-sandbox", "clean"), "opd2515-sandbox-snap-clean")
        self.assertEqual(vs.snap_vm_name("opd", "pre unlock/1"), "opd-snap-pre-unlock-1")
        with self.assertRaises(ValueError):
            vs.snap_vm_name("opd", "///")

    def test_detect_default_base_prefers_cached_macos(self) -> None:
        vms = [
            {"Source": "OCI", "Name": "ghcr.io/cirruslabs/ubuntu:24.04", "State": "stopped"},
            {"Source": "OCI", "Name": "ghcr.io/cirruslabs/macos-tahoe-vanilla:26.6.2", "State": "stopped"},
        ]
        self.assertEqual(vs.detect_default_base(vms), "ghcr.io/cirruslabs/macos-tahoe-vanilla:26.6.2")
        self.assertEqual(vs.detect_default_base([]), vs.DEFAULT_BASE_IMAGE)

    def test_format_vm_run_command_shell_vs_argv(self) -> None:
        # Single-string shell pipeline is preserved verbatim for guest SSH shell
        self.assertEqual(vs.format_vm_run_command(["echo hi && ls /tmp"]), "echo hi && ls /tmp")
        # Multi-element argv is safely shell-quoted
        self.assertEqual(vs.format_vm_run_command(["ls", "-la", "/tmp/my dir"]), "ls -la '/tmp/my dir'")

    def test_find_vm_entry_and_status_without_tart(self) -> None:
        vms = [{"Name": "opd2515-sandbox", "State": "stopped"}]
        self.assertIsNotNone(vs.find_vm_entry(vms, "opd2515-sandbox"))
        self.assertIsNone(vs.find_vm_entry(vms, "missing-snap"))
        st = vs.build_status(None)
        self.assertFalse(st["ready"])
        self.assertIn("hint", st)


if __name__ == "__main__":
    unittest.main()
