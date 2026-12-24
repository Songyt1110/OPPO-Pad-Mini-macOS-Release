#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Host unit tests for scripts/check_pr_hygiene.py safety and workflow guardrails."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))

import check_pr_hygiene as cph  # noqa: E402


class CheckPrHygieneTests(unittest.TestCase):
    def test_probe_steps_syntax_valid_and_invalid(self) -> None:
        ok_data = b"""# comment
@fail-regex PANIC
@summary-regex \\[sys\\]
wait:\\[hwmon\\] ready::30
exec:sys health::smmu_err=0::10
assert:smmu_err=0::3
@on-fail
exec?:sys snap::smmu_err=::6
@always
sleep:1
"""
        self.assertEqual(cph._check_probe_steps_syntax("scripts/probes/ok.steps", ok_data), [])

        bad_colon = b"exec?:usb status::\\[usb\\] alt:::6\n"
        errs = cph._check_probe_steps_syntax("scripts/probes/bad.steps", bad_colon)
        self.assertTrue(any(":::" in e for e in errs), errs)

        bad_dir = b"unknown_cmd:foo\n"
        errs2 = cph._check_probe_steps_syntax("scripts/probes/bad2.steps", bad_dir)
        self.assertTrue(any("unrecognized probe directive" in e for e in errs2), errs2)

        empty_errs = cph._check_probe_steps_syntax("scripts/probes/empty.steps", b"# only comment\n")
        self.assertTrue(any("no executable steps" in e for e in empty_errs), empty_errs)

    def test_all_repo_probes_exist_and_parse(self) -> None:
        pdir = ROOT / "scripts/probes"
        self.assertTrue(pdir.is_dir(), "scripts/probes/ must exist")
        for _, names in cph.PROBE_RULES:
            for name in names:
                self.assertTrue((pdir / f"{name}.steps").is_file(), f"Missing PROBE_RULES target: {name}.steps")
        self.assertTrue((pdir / "coldboot_b1.steps").is_file())
        for sf in sorted(pdir.glob("*.steps")):
            errs = cph._check_probe_steps_syntax(str(sf.relative_to(ROOT)), sf.read_bytes())
            self.assertEqual(errs, [], f"Probe syntax error in {sf.name}: {errs}")

    def test_board_toml_kernel_args_limit(self) -> None:
        real_bt = ROOT / "board/opd2515/board.toml"
        self.assertIsNone(cph._check_board_toml_kernel_args("board/opd2515/board.toml", real_bt.read_bytes()))

        ok_toml = b'[boot]\nkernel_args = ["cpus=8", "smp=1"]\n'
        self.assertIsNone(cph._check_board_toml_kernel_args("board/opd2515/board.toml", ok_toml))

        too_long = ('[boot]\nkernel_args = ["' + ("a" * 1020) + '"]\n').encode("utf-8")
        err = cph._check_board_toml_kernel_args("board/opd2515/board.toml", too_long)
        self.assertIsNotNone(err)
        self.assertIn("1020", err or "")

    def test_personal_host_path_regex(self) -> None:
        self.assertIsNotNone(cph.RE_PERSONAL_HOST_PATH.search("/Users/alice/project/foo.py"))
        self.assertIsNone(cph.RE_PERSONAL_HOST_PATH.search("/Users/macos/Library/Firmware/foo.bin"))
        self.assertIsNone(cph.RE_PERSONAL_HOST_PATH.search("/Users/Shared/cache"))
        self.assertIsNone(cph.RE_PERSONAL_HOST_PATH.search("/Users/runner/work/repo"))

    def test_gate_c_platform_routing(self) -> None:
        docs_only = [("M", "README.md"), ("M", "docs/BUILD_FROM_SOURCE.md")]
        self.assertFalse(cph._needs_gate_c(docs_only))
        self.assertFalse(cph._needs_gate_c_macos(docs_only))

        portable_cpp = [
            ("M", "board/opd2515/package/Opd2515Bluetooth.c"),
            ("M", "board/opd2515/package/Opd2515BtProto.h"),
            ("M", "tests/bt_host_test.cpp"),
        ]
        self.assertTrue(cph._needs_gate_c(portable_cpp))
        self.assertFalse(cph._needs_gate_c_macos(portable_cpp))

        portable_py = [("M", "scripts/build_shngroot.py"), ("M", "tests/test_build_shngroot.py")]
        self.assertTrue(cph._needs_gate_c(portable_py))
        self.assertFalse(cph._needs_gate_c_macos(portable_py))

        swift_app = [("M", "tools/tablet/OPDTouchControl/Keyboard/OPDKeyboardEngine.swift")]
        self.assertTrue(cph._needs_gate_c(swift_app))
        self.assertTrue(cph._needs_gate_c_macos(swift_app))

        ota_script = [("M", "scripts/ota_local_build.py")]
        self.assertTrue(cph._needs_gate_c(ota_script))
        self.assertTrue(cph._needs_gate_c_macos(ota_script))

        ci_workflow = [("M", ".github/workflows/pr-ci.yml")]
        self.assertTrue(cph._needs_gate_c(ci_workflow))
        self.assertTrue(cph._needs_gate_c_macos(ci_workflow))

        # Non-Swift/ObjC tablet scripts, plists, and pure C helpers stay on fast Linux path
        tablet_non_macos = [
            ("M", "tools/tablet/OPDUnlock/restore_authdb.sh"),
            ("M", "tools/tablet/OPDTouchControl/org.unixnu.opd-touch-ui.plist"),
            ("M", "tools/tablet/opd-hw-check.c"),
            ("M", "tools/tablet/OPDInputMethod/default.custom.yaml"),
        ]
        self.assertTrue(cph._needs_gate_c(tablet_non_macos))
        self.assertFalse(cph._needs_gate_c_macos(tablet_non_macos))

        # Tablet ObjC/C++ headers included by macOS tests still run macOS Gate C
        self.assertTrue(cph._needs_gate_c_macos([("M", "tools/tablet/OPDUnlock/OPDUnlockSystem.h")]))
        self.assertTrue(cph._needs_gate_c_macos([("M", "tools/tablet/OPDUnlock/opd-unlockd.mm")]))

        # check_pr_hygiene.py runs only on Ubuntu and its unit tests are portable
        self.assertFalse(cph._needs_gate_c_macos([("M", "scripts/check_pr_hygiene.py")]))

    def test_preflight_audit_diff_macos_routing(self) -> None:
        changed = [
            ("A", "scripts/extract_display_icc.py"),
            ("A", "tests/test_display_icc_extractor.py"),
            ("M", "scripts/preflight_audit.py"),
        ]
        # Fail-closed when diff is missing or empty
        self.assertTrue(cph._needs_gate_c_macos(changed, preflight_diff=None))
        self.assertTrue(cph._needs_gate_c_macos(changed, preflight_diff=""))

        # Pure portable Python test registration in preflight_audit.py skips macOS queue
        portable_single = (
            "diff --git a/scripts/preflight_audit.py b/scripts/preflight_audit.py\n"
            "@@ -1140,0 +1141,1 @@ def gate_c_host_unit_test(\n"
            '+        ("test_display_icc_extractor", "tests/test_display_icc_extractor.py", ["scripts/extract_display_icc.py"]),\n'
        )
        self.assertFalse(cph._needs_gate_c_macos(changed, preflight_diff=portable_single))

        portable_multi = (
            "diff --git a/scripts/preflight_audit.py b/scripts/preflight_audit.py\n"
            "@@ -1221,0 +1222,5 @@ def gate_c_host_unit_test(\n"
            '+        ("test_foo", "tests/test_foo.py", [\n'
            '+            "scripts/foo.py",\n'
            '+            "scripts/bar.py",\n'
            '+        ]),\n'
        )
        self.assertFalse(cph._needs_gate_c_macos(changed, preflight_diff=portable_multi))

        # Any executable code edit in preflight_audit.py fails closed to macOS
        code_edit = (
            "diff --git a/scripts/preflight_audit.py b/scripts/preflight_audit.py\n"
            "@@ -960,1 +960,1 @@ def gate_c_host_unit_test(\n"
            "-    if run_macos:\n"
            "+    if run_macos and True:\n"
        )
        self.assertTrue(cph._needs_gate_c_macos(changed, preflight_diff=code_edit))

        # Registering a tuple that watches a macOS/OTA script fails closed to macOS
        ota_watched = (
            "diff --git a/scripts/preflight_audit.py b/scripts/preflight_audit.py\n"
            "@@ -1221,0 +1222,1 @@ def gate_c_host_unit_test(\n"
            '+        ("test_foo", "tests/test_foo.py", ["scripts/build_ota_manifest.py"]),\n'
        )
        self.assertTrue(cph._needs_gate_c_macos(changed, preflight_diff=ota_watched))

    def test_pr_ci_skips_macos_on_draft_and_triggers_on_ready(self) -> None:
        wf = (ROOT / ".github/workflows/pr-ci.yml").read_text(encoding="utf-8")
        self.assertIn("ready_for_review", wf)
        self.assertIn("github.event.pull_request.draft != true", wf)
        self.assertIn("run-macos-ci", wf)

    def test_ctl_hw_dynamic_sysctl_regex(self) -> None:
        self.assertIsNotNone(cph.RE_CTL_HW_DYNAMIC_SYSCTL.search("gOid.oid_parent = &sysctl__hw_children;"))
        self.assertIsNotNone(cph.RE_CTL_HW_DYNAMIC_SYSCTL.search("SYSCTL_INT(_hw, OID_AUTO, foo, CTLFLAG_RW, &v, 0, \"\");"))
        self.assertIsNone(cph.RE_CTL_HW_DYNAMIC_SYSCTL.search("gOid.oid_parent = &sysctl__kern_children;"))
        self.assertIsNone(cph.RE_CTL_HW_DYNAMIC_SYSCTL.search("const bool r = name[0] == CTL_HW && name[1] == HW_PAGESIZE;"))

    def test_new_source_spdx_check(self) -> None:
        ok = b"// SPDX-License-Identifier: BSD-2-Clause-Patent\nint main() { return 0; }\n"
        bad = b"// No license header\nint main() { return 0; }\n"
        self.assertIsNone(cph._check_new_source_spdx("board/opd2515/package/Opd2515Foo.cpp", ok))
        self.assertIsNotNone(cph._check_new_source_spdx("board/opd2515/package/Opd2515Foo.cpp", bad))
        # Patches under board/opd2515/patches/ are exempt
        self.assertIsNone(cph._check_new_source_spdx("board/opd2515/patches/xnu/0010-foo.patch", bad))

    def test_orphan_host_test_detection(self) -> None:
        preflight = 'tests/bt_host_test.cpp\ntests/display_host_test.cpp\n'
        others = {
            "tests/display_host_test.cpp": '#include "idle_cases_test.cpp"\n',
        }
        test_body = b"// SPDX-License-Identifier: BSD-2-Clause-Patent\nint main() { return 0; }\n"
        self.assertIsNone(cph._check_registered_host_test("tests/bt_host_test.cpp", test_body, preflight, others))
        self.assertIsNone(cph._check_registered_host_test("tests/idle_cases_test.cpp", test_body, preflight, others))
        err = cph._check_registered_host_test("tests/orphan_host_test.cpp", test_body, preflight, others)
        self.assertIsNotNone(err)
        self.assertIn("preflight_audit.py", err or "")

    def test_cross_subsystem_detection(self) -> None:
        single = [
            ("M", "board/opd2515/package/Opd2515Wifi.cpp"),
            ("M", "board/opd2515/package/Opd2515Stage6.cpp"),
            ("M", "board/opd2515/package/Opd2515Rproc.cpp"),
        ]
        self.assertEqual(cph._detect_driver_subsystems(single), ["wifi"])

        multi = [
            ("M", "board/opd2515/package/Opd2515DpuProbe.cpp"),
            ("M", "board/opd2515/package/Opd2515Camera.cpp"),
            ("M", "board/opd2515/package/Opd2515Rtc.cpp"),
        ]
        self.assertEqual(cph._detect_driver_subsystems(multi), ["display", "camera", "power"])

    def test_probe_suite_syntax_and_autoreset_board_toml_redline(self) -> None:
        good_suite = b"@description Smoke\n@post-decode power\nhwmon_m1\nufs_qd32.steps\n"
        self.assertEqual(
            cph._check_probe_suite_syntax(
                "scripts/probes/suites/smoke.suite",
                good_suite,
                lambda p: p in {"scripts/probes/hwmon_m1.steps", "scripts/probes/ufs_qd32.steps"},
            ),
            [],
        )
        # Empty suite, bad @post-decode, and missing probe must all be rejected
        empty_errs = cph._check_probe_suite_syntax("scripts/probes/suites/empty.suite", b"# comment\n", lambda _: True)
        self.assertTrue(any("0 probes" in e for e in empty_errs))
        bad_errs = cph._check_probe_suite_syntax(
            "scripts/probes/suites/bad.suite",
            b"@post-decode bogus\nmissing_probe\n",
            lambda _: False,
        )
        self.assertEqual(len(bad_errs), 2)

        # Non-zero or bare opd-autoreset in board.toml must be blocked; 0 or absent is allowed
        bad_toml = b'[boot]\nkernel_args = ["serial=3", "opd-autoreset=300"]\n'
        err = cph._check_board_toml_kernel_args("board/opd2515/board.toml", bad_toml)
        self.assertIsNotNone(err)
        self.assertIn("opd-autoreset", err or "")
        bare_toml = b'[boot]\nkernel_args = ["serial=3", "opd-autoreset"]\n'
        self.assertIsNotNone(cph._check_board_toml_kernel_args("board/opd2515/board.toml", bare_toml))
        zero_toml = b'[boot]\nkernel_args = ["serial=3", "opd-autoreset=0"]\n'
        self.assertIsNone(cph._check_board_toml_kernel_args("board/opd2515/board.toml", zero_toml))
        ok_toml = b'[boot]\nkernel_args = ["serial=3"]\n'
        self.assertIsNone(cph._check_board_toml_kernel_args("board/opd2515/board.toml", ok_toml))

    def test_vendor_kernel_repo_and_gpl_boundary_guardrails(self) -> None:
        # Vendor OPPO kernel repo directories must be blocked anywhere in the tree
        for bad_path in (
            "android_kernel_common_oppo_sm8845/drivers/foo.c",
            "android_kernel_oppo_sm8845/build.config",
            "android_kernel_modules_and_devicetree_oppo_sm8845/qcom/foo.dtsi",
            "vendor/oppo-kernel/arch/arm64/boot/dts/bar.dts",
        ):
            self.assertTrue(
                any(p.search(bad_path) for p in cph.FORBIDDEN_VENDOR_REPO_PATTERNS),
                f"Expected vendor kernel repo path to be rejected: {bad_path}",
            )
        self.assertFalse(
            any(p.search("board/opd2515/package/Opd2515PowerProto.h") for p in cph.FORBIDDEN_VENDOR_REPO_PATTERNS)
        )

        # Copyleft GPL SPDX headers and Linux MODULE_LICENSE / EXPORT_SYMBOL_GPL must fail in non-GPL trees
        gpl_src = b"// SPDX-License-Identifier: GPL-2.0-only\nint f(void) { return 0; }\n"
        self.assertIsNotNone(cph._check_gpl_boundary("board/opd2515/package/Opd2515Foo.cpp", gpl_src))
        self.assertIsNotNone(cph._check_gpl_boundary("scripts/foo.py", b"# SPDX-License-Identifier: GPL-3.0\n"))
        self.assertIsNotNone(
            cph._check_gpl_boundary(
                "board/opd2515/package/Opd2515Foo.cpp",
                b'// SPDX-License-Identifier: BSD-2-Clause-Patent\nMODULE_LICENSE("GPL v2");\n',
            )
        )
        self.assertIsNotNone(
            cph._check_gpl_boundary(
                "board/opd2515/package/Opd2515Foo.cpp",
                b"// SPDX-License-Identifier: BSD-2-Clause-Patent\nEXPORT_SYMBOL_GPL(opd_foo);\n",
            )
        )

        # Permissive dual-license, BSD-2-Clause-Patent, GPLL0 hardware identifiers, and isolated GPL trees must pass
        self.assertIsNone(
            cph._check_gpl_boundary(
                "board/opd2515/package/Opd2515Stage6.cpp",
                b"// SPDX-License-Identifier: BSD-2-Clause-Patent\nconstexpr uint32_t kGccGpll0Vote = 1;\n",
            )
        )
        self.assertIsNone(
            cph._check_gpl_boundary(
                "board/opd2515/package/Opd2515Dual.h",
                b"/* SPDX-License-Identifier: GPL-2.0 OR BSD-2-Clause */\nint ok = 1;\n",
            )
        )
        self.assertIsNone(cph._check_gpl_boundary("board/opd2515/package/qcom_iris/src/IrisCore.c", gpl_src))
        self.assertIsNone(
            cph._check_gpl_boundary(
                "scripts/ebpf/opd2515_trace.bpf.c",
                b'/* SPDX-License-Identifier: GPL-2.0 */\nchar LICENSE[] = "GPL";\n',
            )
        )


if __name__ == "__main__":
    unittest.main()
