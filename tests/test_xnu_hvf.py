#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Host unit tests for scripts/test_xnu_hvf.py."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import test_xnu_hvf as hvf


class TestXnuHvfTests(unittest.TestCase):
    def test_build_hvf_command_modes_and_abs_paths(self) -> None:
        cmd_armvirt = hvf.build_hvf_command(
            kernel=Path("rel/kernel.macho"),
            output_dir=Path("rel/out"),
            timeout_sec=30,
            mode="armvirt",
        )
        self.assertIn("--qemu-accel", cmd_armvirt)
        self.assertIn("hvf", cmd_armvirt)
        self.assertIn("--armvirt", cmd_armvirt)
        self.assertIn("--require-crypto14", cmd_armvirt)
        k_idx = cmd_armvirt.index("--kernel") + 1
        o_idx = cmd_armvirt.index("--output") + 1
        self.assertTrue(Path(cmd_armvirt[k_idx]).is_absolute())
        self.assertTrue(Path(cmd_armvirt[o_idx]).is_absolute())

        # Upstream probe-darwinboot-xnu.py requires --armvirt with --armdt-platform and HVF!
        cmd_armdt = hvf.build_hvf_command(
            kernel=Path("/tmp/kernel.macho"),
            output_dir=Path("/tmp/out"),
            mode="armdt",
        )
        self.assertIn("--armvirt", cmd_armdt)
        self.assertIn("--armdt-platform", cmd_armdt)

        cmd_custom = hvf.build_hvf_command(
            kernel=Path("/tmp/kernel.macho"),
            output_dir=Path("/tmp/out"),
            mode="custom",
            extra_args=["--smp", "2"],
        )
        self.assertIn("--armvirt", cmd_custom)
        self.assertIn("--smp", cmd_custom)

        with self.assertRaises(ValueError):
            hvf.build_hvf_command(kernel=Path("/tmp/k"), output_dir=Path("/tmp/o"), timeout_sec=999)

    def test_status_structure(self) -> None:
        st = hvf.collect_status()
        for key in ("hvf_supported", "unixnu_present", "ready_for_offline_audit", "ready_for_hvf_boot"):
            self.assertIn(key, st)
        self.assertTrue(st["ready_for_offline_audit"])


if __name__ == "__main__":
    unittest.main()
