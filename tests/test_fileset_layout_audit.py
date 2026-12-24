# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Exercise Gate D with synthetic Mach-O filesets, including XnuPrelink's overflow fallback."""
from __future__ import annotations

from contextlib import redirect_stdout
import io
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import preflight_audit as audit


def image(filetype, commands):
    loads = b"".join(commands)
    return struct.pack("<8I", 0xFEEDFACF, 0x100000C, 2, filetype, len(commands), len(loads), 0, 0) + loads


def segment(name, address, size, bss_end=None):
    section = b""
    if bss_end is not None:
        section = struct.pack("<16s16sQQ8I", b"__bss", name, address, bss_end - address, *([0] * 8))
    return struct.pack("<II16s4Q4I", 0x19, 72 + len(section), name, address, size, 0, 0,
                       3, 3, int(bool(section)), 0) + section


def entry(name, offset):
    label = (name + b"\0").ljust((len(name) + 8) & ~7, b"\0")
    return struct.pack("<IIQQII", 0x80000035, 32 + len(label), 0, offset, 32, 0) + label


def fileset(*, marker=0x18000, marker_size=0, slack=4096, fallback=False, omit=None):
    base = 0x30000 if fallback else 0x10000
    native_size = 0xC000 if slack < 0 else 0x8000
    root = [
        segment(b"__DATA", 0x10000, 0x10000),
        entry(b"com.apple.driver.Later", 0x800),
        entry(b"com.apple.kernel", 0x400),
        entry(b"com.apple.kec.Libm", 0xC00),
    ]
    if fallback:
        root.append(segment(b"__NATIVE_DATA", base, native_size))
    native = [
        segment(b"__DATA", base, native_size, base + 0x8000 - slack),
        segment(b"__PRELINK_DATA", marker, marker_size),
    ]
    if omit is not None:
        commands, index = omit
        del (root if commands == "root" else native)[index]
    # Fileset entries deliberately appear out of address order. Empty markers
    # and segments outside root __DATA do not consume space in the hole.
    later = image(11, [segment(b"__DATA", 0x1A000, 32), segment(b"__TEXT", 0x8000, 16)])
    first = image(11, [segment(b"__EMPTY", 0x14000, 0), segment(b"__DATA", 0x18000, 16)])
    return (image(12, root).ljust(0x400, b"\0") + image(2, native).ljust(0x400, b"\0")
            + later.ljust(0x400, b"\0") + first)


class FilesetLayoutTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.kernel = Path(directory.name) / "kernel.macho"

    def check_layout(self, contents):
        self.kernel.write_bytes(contents)
        output = io.StringIO()
        with redirect_stdout(output):
            errors = audit.audit_fileset_layout(self.kernel)
        return "\n".join(errors), output.getvalue()

    def test_first_kext_and_exact_warning_boundary(self):
        errors, output = self.check_layout(fileset())
        self.assertEqual(errors, "")
        self.assertIn("com.apple.kec.Libm", output)
        self.assertIn("hole=0x8000", output)
        self.assertIn("__bss end=0x17000", output)
        self.assertIn("remaining=4096 B", output)
        self.assertNotIn("WARNING", output)
        errors, output = self.check_layout(fileset(slack=4095))
        self.assertEqual(errors, "")
        self.assertIn("WARNING", output)
        self.assertIn("remaining=4095 B", output)

    def test_fallback_reports_both_failures_and_projects_original_hole(self):
        errors, output = self.check_layout(fileset(fallback=True, marker=0x3C000, slack=-2937))
        self.assertIn("__NATIVE_DATA", errors)
        self.assertIn("segKCDATAB + segSizeKCDATA < segPRELINKDATAB", errors)
        self.assertIn("overrun=0x1c000", errors)
        self.assertIn("remaining=-2937 B", output)

    def test_native_data_cannot_overwrite_the_first_kext(self):
        errors, _ = self.check_layout(fileset(slack=-1))
        self.assertIn("native __DATA outside root hole", errors)

    def test_native_data_cannot_skip_past_libm(self):
        # A displaced kernel must not move the start of the leading hole past Libm.
        data = bytearray(fileset())
        struct.pack_into("<QQ", data, 0x400 + 32 + 24, 0x19000, 0x1000)
        struct.pack_into("<QQ", data, 0x400 + 32 + 72 + 32, 0x19000, 0x800)
        errors, _ = self.check_layout(data)
        self.assertIn("native __DATA outside root hole", errors)

    def test_bss_must_be_contained_in_native_data(self):
        data = bytearray(fileset())
        struct.pack_into("<Q", data, 0x400 + 32 + 72 + 40, 0x8001)
        errors, _ = self.check_layout(data)
        self.assertIn("__DATA,__bss outside segment", errors)

    def test_fallback_alone_is_fatal(self):
        errors, _ = self.check_layout(fileset(fallback=True))
        self.assertIn("__NATIVE_DATA", errors)

    def test_empty_marker_at_either_root_boundary_is_valid(self):
        for marker in (0x10000, 0x20000):
            with self.subTest(marker=marker):
                errors, _ = self.check_layout(fileset(marker=marker))
                self.assertEqual(errors, "")

    def test_arm_vm_init_assertions(self):
        for addr, size, reason in [
            (0, 0, "segPRELINKDATAB == 0"),
            (0x18000, 1, "segSizePRELINKDATA != 0"),
            (0xFFFF, 0, "segKCDATAB > segPRELINKDATAB"),
            (0x20001, 0, "segKCDATAB + segSizeKCDATA < segPRELINKDATAB"),
        ]:
            with self.subTest(addr=addr, size=size):
                errors, _ = self.check_layout(fileset(marker=addr, marker_size=size))
                self.assertIn(reason, errors)

    def test_missing_required_commands(self):
        for group, index, name in [
            ("root", 0, "__DATA"), ("root", 2, "com.apple.kernel"),
            ("native", 0, "__DATA"), ("native", 1, "__PRELINK_DATA"),
        ]:
            with self.subTest(group=group, index=index):
                errors, _ = self.check_layout(fileset(omit=(group, index)))
                self.assertIn(name, errors)

    def test_malformed_headers_commands_and_kext_offsets(self):
        valid = fileset()
        for offset, value in [(0, 0), (12, 2), (36, 0), (0x400 + 32 + 64, 9), (104 + 16, 0xFFFFFFF0)]:
            with self.subTest(offset=offset):
                data = bytearray(valid)
                struct.pack_into("<I", data, offset, value)
                errors, _ = self.check_layout(data)
                self.assertTrue(errors)
        for contents in (b"", valid[:20], valid[:-1]):
            with self.subTest(length=len(contents)):
                errors, _ = self.check_layout(contents)
                self.assertTrue(errors)

    def test_gate_d_checks_kernel_even_if_boot_image_missing(self):
        self.kernel.write_bytes(fileset(fallback=True))
        with patch.object(audit, "KERNEL_MACHO", self.kernel), \
                patch.object(audit, "BOOT_IMG", self.kernel.with_suffix(".img")), redirect_stdout(io.StringIO()):
            errors = "\n".join(audit.gate_d_image_check())
        self.assertIn("__NATIVE_DATA", errors)
        self.assertIn("missing boot image", errors)

    def test_gate_d_still_checks_image_size_with_bad_fileset(self):
        self.kernel.write_bytes(fileset(fallback=True))
        boot = self.kernel.with_suffix(".img")
        boot.write_bytes(b"short")
        with patch.object(audit, "KERNEL_MACHO", self.kernel), \
                patch.object(audit, "BOOT_IMG", boot), redirect_stdout(io.StringIO()):
            errors = "\n".join(audit.gate_d_image_check())
        self.assertIn("__NATIVE_DATA", errors)
        self.assertIn("unexpected boot image size 5", errors)


if __name__ == "__main__":
    unittest.main()
