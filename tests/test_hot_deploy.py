#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Host unit tests for scripts/hot_deploy.py (enforcing L-21 atomic swap-before-pkill)."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import hot_deploy as hd


class HotDeployTests(unittest.TestCase):
    def test_l21_atomic_swap_precedes_pkill_and_chown(self) -> None:
        spec = hd.resolve_companion("OPDTouchControl")
        script = hd.build_atomic_swap_shell(spec, "/tmp/opd-hot-OPDTouchControl.tar.gz")
        mv_idx = script.find("mv /tmp/opd-hot-OPDTouchControl.stage/OPDTouchControl.app /Applications/OPDTouchControl.app")
        pkill_idx = script.find("pkill -x OPDTouchControl")
        self.assertGreater(mv_idx, 0)
        self.assertGreater(pkill_idx, mv_idx, "L-21 VIOLATION: atomic mv MUST precede pkill!")

        # System daemon (OPDUnlock / OPDUpdater) wraps ALL privileged ops in ONE sudo subshell
        spec_unlock = hd.resolve_companion("OPDUnlock")
        s_unlock = hd.build_atomic_swap_shell(spec_unlock, "/tmp/opd-hot-OPDUnlock.tar.gz", use_sudo_stdin=True)
        self.assertEqual(s_unlock.count("sudo -S"), 1, "Must use ONE sudo -S subshell over non-TTY SSH")
        self.assertIn("chown -R root:wheel", s_unlock)
        self.assertEqual(spec_unlock.remote_binary_path, "/Library/Application Support/org.unixnu.OPDUnlock/opd-unlockd")

        # Root daemon verify shell also runs stat + lsof under ONE sudo subshell
        v_unlock = hd.build_verify_shell(spec_unlock, use_sudo_stdin=True)
        self.assertTrue(v_unlock.startswith("sudo -S -p '' bash -euo pipefail -c "))
        self.assertEqual(v_unlock.count("sudo -S"), 1)

        # OPDInputMethod is on-demand InputMethodKit, not KeepAlive
        self.assertFalse(hd.resolve_companion("OPDInputMethod").is_keepalive)

        spec_upd = hd.resolve_companion("OPDUpdater")
        self.assertEqual(spec_upd.remote_binary_path, "/Library/Application Support/org.unixnu.OPDUpdater/opd-updater")
        self.assertEqual(spec_upd.process_name, "opd-updater")

    def test_lsof_audit_rejects_ghost_old_inode(self) -> None:
        expected = "/Applications/OPDTouchControl.app/Contents/MacOS/OPDTouchControl"
        good_out = (
            "OPDTouchC 1234 macos txt REG 1,14 234567 999 /Applications/OPDTouchControl.app/Contents/MacOS/OPDTouchControl\n"
        )
        res_good = hd.parse_lsof_audit(good_out, expected)
        self.assertTrue(res_good["ok"])
        self.assertEqual(res_good["ghost_old_paths"], [])

        ghost_out = (
            "OPDTouchC 1234 macos txt REG 1,14 234567 999 /Applications/OPDTouchControl.app.old/Contents/MacOS/OPDTouchControl\n"
        )
        res_ghost = hd.parse_lsof_audit(ghost_out, expected)
        self.assertFalse(res_ghost["ok"])
        self.assertEqual(len(res_ghost["ghost_old_paths"]), 1)

        # Standalone daemon path verification (no Contents/MacOS/)
        daemon_bin = "/Library/Application Support/org.unixnu.OPDUpdater/opd-updater"
        daemon_lsof = f"opd-updat 555 root txt REG 1,14 123456 888 {daemon_bin}\n"
        self.assertTrue(hd.parse_lsof_audit(daemon_lsof, daemon_bin)["ok"])

    def test_all_companions_resolve_and_build_scripts_exist(self) -> None:
        for name in ("OPDTouchControl", "OPDUnlock", "OPDUnlockPlugin", "OPDInputMethod", "OPDPenBridge", "OPDUpdater", "OPDMark"):
            spec = hd.resolve_companion(name)
            self.assertEqual(spec.name, name)
            self.assertTrue((ROOT / spec.build_script).is_file(), f"Missing build_script for {name}: {spec.build_script}")
        with self.assertRaises(KeyError):
            hd.resolve_companion("NoSuchApp")


if __name__ == "__main__":
    unittest.main()
