#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Host-side regression tests for on-device OTA defconfig and kernelcache download."""
from __future__ import annotations

import hashlib
import io
import os
import plistlib
import subprocess
import sys
import tarfile
import tempfile
import unittest
import zipfile
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import ota_local_build as olb


class RangeResponse(io.BytesIO):
    def __init__(self, body: bytes, status: int, headers: dict[str, str]):
        super().__init__(body)
        self.status = status
        self.headers = headers
        self.read_sizes = []

    def read(self, size: int = -1) -> bytes:
        self.read_sizes.append(size)
        return super().read(size)


class KernelcacheRangeTests(unittest.TestCase):
    url = "https://example.invalid/synthetic.ipsw"

    def test_server_ignoring_range_is_rejected_before_body_read(self) -> None:
        response = RangeResponse(b"whole file", 200, {"Content-Length": "10"})
        with patch.object(olb.urllib.request, "urlopen", return_value=response):
            with self.assertRaisesRegex(RuntimeError, "206"):
                olb._http_range(self.url, 4, 7)
        self.assertEqual(response.read_sizes, [])

    def test_inconsistent_range_headers_are_rejected_before_body_read(self) -> None:
        cases = (
            {},
            {"Content-Range": "bytes 3-6/20"},
            {"Content-Range": "bytes 4-8/20"},
            {"Content-Range": "bytes 4-7/7"},
            {"Content-Range": "bytes 4-7/20", "Content-Length": "5"},
            {"Content-Range": "bytes 4-7/20", "Content-Encoding": "gzip"},
        )
        for headers in cases:
            with self.subTest(headers=headers):
                response = RangeResponse(b"test", 206, headers)
                with patch.object(olb.urllib.request, "urlopen", return_value=response):
                    with self.assertRaises(RuntimeError):
                        olb._http_range(self.url, 4, 7)
                self.assertEqual(response.read_sizes, [])

    def test_short_and_overlong_bodies_are_rejected_with_bounded_read(self) -> None:
        for body in (b"abc", b"abcde" * 100):
            with self.subTest(length=len(body)):
                response = RangeResponse(body, 206, {"Content-Range": "bytes 4-7/20"})
                with patch.object(olb.urllib.request, "urlopen", return_value=response):
                    with self.assertRaisesRegex(RuntimeError, "length"):
                        olb._http_range(self.url, 4, 7)
                self.assertEqual(response.read_sizes, [5])

    def test_range_bounds_and_representation_length_match_head(self) -> None:
        with patch.object(olb.urllib.request, "urlopen") as open_url:
            for start, end in ((-1, 3), (8, 7), (4, 20)):
                with self.subTest(start=start, end=end):
                    with self.assertRaisesRegex(RuntimeError, "Invalid IPSW byte range"):
                        olb._http_range(self.url, start, end, total_length=20)
            open_url.assert_not_called()

        response = RangeResponse(b"test", 206, {"Content-Range": "bytes 4-7/25"})
        with patch.object(olb.urllib.request, "urlopen", return_value=response):
            with self.assertRaisesRegex(RuntimeError, "Content-Range size"):
                olb._http_range(self.url, 4, 7, total_length=20)
        self.assertEqual(response.read_sizes, [])

    def test_head_requires_a_positive_size(self) -> None:
        for length in ("", "0", "not-a-number"):
            with self.subTest(length=length):
                response = RangeResponse(b"", 200, {"Content-Length": length})
                with patch.object(olb.urllib.request, "urlopen", return_value=response):
                    with self.assertRaisesRegex(RuntimeError, "HEAD"):
                        olb._http_content_length(self.url)

    def test_exact_partial_content_is_accepted(self) -> None:
        for content_range in ("bytes 4-7/20", "bytes 4-7/*"):
            with self.subTest(content_range=content_range):
                response = RangeResponse(b"test", 206, {
                    "Content-Range": content_range, "Content-Length": "4",
                })
                with patch.object(olb.urllib.request, "urlopen", return_value=response) as open_url:
                    self.assertEqual(olb._http_range(self.url, 4, 7, total_length=20), b"test")
                request = open_url.call_args.args[0]
                self.assertEqual(request.get_header("Range"), "bytes=4-7")
                self.assertEqual(request.get_header("Accept-encoding"), "identity")
                self.assertEqual(response.read_sizes, [5])

    def test_kernelcache_fetch_uses_ranges_and_publishes_verified_data(self) -> None:
        # A real synthetic ZIP with an independent BuildManifest and IM4P envelope.
        kc_name = "kernelcache.release.synthetic"
        def der(tag: int, content: bytes) -> bytes:
            return bytes((tag, len(content))) + content
        packed = b"synthetic lzfse payload"
        im4p = der(0x30, der(0x16, b"IM4P") + der(0x16, b"krnl")
                   + der(0x16, b"test") + der(4, packed))
        manifest = plistlib.dumps({"BuildIdentities": [
            {"Manifest": {"KernelCache": {"Info": {"Path": kc_name}}}},
        ]})
        archive = io.BytesIO()
        with zipfile.ZipFile(archive, "w", compression=zipfile.ZIP_DEFLATED) as tf:
            tf.writestr("BuildManifest.plist", manifest)
            tf.writestr(kc_name, im4p)
        ipsw = archive.getvalue()
        decoded = b"\xcf\xfa\xed\xfe" + b"synthetic arm64 kernelcache"
        digest = hashlib.sha256(decoded).hexdigest()

        responses = []
        def open_url(request, timeout):
            if request.get_method() == "HEAD":
                self.assertEqual(request.get_header("Accept-encoding"), "identity")
                return RangeResponse(b"", 200, {"Content-Length": str(len(ipsw))})
            start, end = map(int, request.get_header("Range").removeprefix("bytes=").split("-"))
            data = ipsw[start:end + 1]
            response = RangeResponse(data, 206, {
                "Content-Range": f"bytes {start}-{end}/{len(ipsw)}",
                "Content-Length": str(len(data)),
            })
            responses.append((request, response, len(data)))
            return response

        def decompress(args, *, check):
            self.assertEqual(Path(args[args.index("-i") + 1]).read_bytes(), packed)
            Path(args[args.index("-o") + 1]).write_bytes(decoded)

        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "kernelcache.decompressed"
            with (patch.object(olb.urllib.request, "urlopen", side_effect=open_url),
                  patch.object(olb.subprocess, "run", side_effect=decompress)):
                result = olb.fetch_apple_kernelcache(
                    out_path=out, ipsw_url=self.url, expected_sha256=digest,
                )
            self.assertEqual(out.read_bytes(), decoded)
            self.assertEqual(result["sha256"], digest)
            self.assertFalse(result["cached"])
        self.assertGreaterEqual(len(responses), 3)
        for request, response, expected in responses:
            self.assertEqual(request.get_header("Accept-encoding"), "identity")
            self.assertEqual(response.read_sizes, [expected + 1])


class OtaDefconfigCacheTests(unittest.TestCase):
    def setUp(self) -> None:
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.workspace = self.root / "workspace"
        self.unixnu = self.workspace / "work/UniXNU"
        self.unixnu.mkdir(parents=True)
        (self.unixnu / ".git").mkdir()
        self.upstream_sha = "a" * 40
        self.upstream_dirty = False
        self.config = self.unixnu / olb.RUNTIME_REL.parent / ".config"
        self.stamp = self.config.parent / "tree/.ota_defconfig_sha"
        self.tar = self.root / "source.tar.gz"
        self.write_source(b"CONFIG_TEST=y\n")
        self.llvm_bin = self.root / "llvm/bin"
        self.defconfig_calls = 0
        self.fail_defconfig = False
        self.create_config = True

    def write_source(self, config: bytes) -> None:
        entries = {
            "README.md": b"synthetic source\n",
            "board/opd2515/board.toml": b"[board]\nname = \"opd2515\"\n",
            "board/opd2515/configs/opd2515_macos_defconfig": config,
        }
        with tarfile.open(self.tar, "w:gz") as tf:
            for name, data in entries.items():
                item = tarfile.TarInfo(name)
                item.size = len(data)
                tf.addfile(item, io.BytesIO(data))

    def fake_run(self, cmd, *args, **kwargs):
        if isinstance(cmd, list) and cmd[:1] == ["./unixnu"]:
            if cmd[1] == "defconfig":
                self.defconfig_calls += 1
                if self.create_config:
                    self.config.parent.mkdir(parents=True, exist_ok=True)
                    self.config.write_text(f"CONFIG_MOCK={self.defconfig_calls}\n", encoding="utf-8")
                if self.fail_defconfig:
                    raise subprocess.CalledProcessError(1, cmd)
            elif cmd[1] == "payload":
                image = self.unixnu / olb.PAYLOAD_IMG_REL
                image.parent.mkdir(parents=True, exist_ok=True)
                image.write_bytes(b"synthetic")
            return subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")
        if isinstance(cmd, list) and cmd[0] == "git" and cmd[-2:] == ["rev-parse", "HEAD"]:
            return subprocess.CompletedProcess(cmd, 0, stdout=self.upstream_sha + "\n", stderr="")
        if isinstance(cmd, list) and cmd[0] == "git" and "status" in cmd:
            return subprocess.CompletedProcess(cmd, 0, stdout=" M profiles/test.config\n" if self.upstream_dirty else "", stderr="")
        self.fail(f"Unexpected host command: {cmd}")

    def build(self) -> None:
        with (patch.object(olb.os, "environ", dict(os.environ, OPD_OTA_BUILDER_MOCK_CMD="")),
              patch.object(olb.os, "symlink"),
              patch.object(olb, "discover_llvm_bin", return_value=self.llvm_bin),
              patch.object(olb, "discover_dtc", return_value=self.root / "dtc"),
              patch.object(olb, "ensure_kernelcache_link", return_value=self.root / "kc"),
              patch.object(olb, "extract_payloads_from_fat32", return_value=("args", [])),
              patch.object(olb.subprocess, "run", side_effect=self.fake_run)):
            result = olb.build_from_source_tarball(source_tarball=self.tar, workspace=self.workspace,
                                                   out_dir=self.root / "out")
            self.assertTrue(result["ok"])

    def test_reuses_only_when_source_defconfig_unchanged(self) -> None:
        self.build()
        self.build()
        self.assertEqual(self.defconfig_calls, 1)
        self.write_source(b"CONFIG_TEST=n\n")
        self.build()
        self.assertEqual(self.defconfig_calls, 2)

    def test_missing_or_changed_generated_config_invalidates_cache(self) -> None:
        self.build()
        self.config.unlink()
        self.build()
        self.assertEqual(self.defconfig_calls, 2)
        self.config.write_text("CONFIG_MANUAL=y\n", encoding="utf-8")
        self.build()
        self.assertEqual(self.defconfig_calls, 3)

    def test_upstream_commit_and_machine_config_invalidate_cache(self) -> None:
        self.build()
        self.upstream_sha = "b" * 40
        self.build()
        self.assertEqual(self.defconfig_calls, 2)
        self.llvm_bin = self.root / "other-llvm/bin"
        self.build()
        self.assertEqual(self.defconfig_calls, 3)

    def test_legacy_stamp_and_dirty_checkout_are_not_reused(self) -> None:
        self.build()
        self.stamp.write_text("old-board-only-hash\n", encoding="utf-8")
        self.build()
        self.assertEqual(self.defconfig_calls, 2)
        self.upstream_dirty = True
        self.build()
        self.assertEqual(self.defconfig_calls, 3)
        self.assertFalse(self.stamp.exists())
        self.build()
        self.assertEqual(self.defconfig_calls, 4)

    def test_failed_defconfig_cannot_leave_a_reusable_stamp(self) -> None:
        self.build()
        self.config.unlink()
        self.fail_defconfig = True
        with self.assertRaises(subprocess.CalledProcessError):
            self.build()
        self.assertFalse(self.stamp.exists())
        self.fail_defconfig = False
        self.build()
        self.assertEqual(self.defconfig_calls, 3)

    def test_success_without_generated_config_is_rejected(self) -> None:
        self.create_config = False
        with self.assertRaisesRegex(RuntimeError, r"\.config"):
            self.build()
        self.assertFalse(self.stamp.exists())

    def test_ensure_workspace_root_policies_preserves_existing_owner_key(self) -> None:
        first = olb.ensure_workspace_root_policies(self.unixnu, [ROOT / "scripts"])
        self.assertIsNotNone(first)
        assert first is not None
        self.assertEqual(
            first["root_content_sha256"],
            "01a067531ff2fc3c200718373aabdefb1c64642859e50afa8cb9661c74a3dfd1",
        )
        second = olb.ensure_workspace_root_policies(self.unixnu, [ROOT / "scripts"])
        self.assertIsNotNone(second)
        assert second is not None
        self.assertEqual(first["trusted_key_sha256"], second["trusted_key_sha256"])


class KernelcacheSelectionTests(unittest.TestCase):
    """Synthetic UniversalMac IPSW with the device order reported in issue #78."""

    def fetch(self, include_target: bool, *, pin_mode: str = "default",
              target_entry: str = "kernelcache.release.mac17j") -> None:
        import hashlib
        import plistlib
        import zipfile

        def der(tag: int, data: bytes) -> bytes:
            return bytes((tag, len(data))) + data

        def im4p(payload: bytes) -> bytes:
            return der(0x30, der(0x16, b"IM4P") + der(0x16, b"krnl")
                       + der(0x16, b"fixture") + der(4, payload))

        def identity(path, device, behavior, chip, board):
            return {
                "Info": {"DeviceClass": device, "RestoreBehavior": behavior},
                "ApChipID": chip, "ApBoardID": board,
                "Manifest": {"KernelCache": {"Info": {"Path": path}}},
            }

        identities = [
            identity("kernelcache.release.mac14j", "j414ap", "Erase", "0x6020", "0x04"),
            identity("kernelcache.release.decoy-update", "k114cap", "Update", "0x6050", "0x04"),
            identity("kernelcache.release.decoy-chip", "k114cap", "Erase", "0x6051", "0x04"),
            identity("kernelcache.release.decoy-board", "k114cap", "Erase", "0x6050", 5),
        ]
        if include_target:
            identities.append(identity(target_entry, "k114cap", "Erase", "0x6050", 4))
        manifest = plistlib.dumps({"BuildIdentities": identities})
        archive = io.BytesIO()
        with zipfile.ZipFile(archive, "w", compression=zipfile.ZIP_DEFLATED) as tf:
            tf.writestr("BuildManifest.plist", manifest)
            for item in identities:
                name = item["Manifest"]["KernelCache"]["Info"]["Path"]
                tf.writestr(name, im4p(name.encode("ascii")))
        ipsw = archive.getvalue()
        target = target_entry if include_target or pin_mode == "default" else "kernelcache.release.mac14j"
        decoded = b"\xcf\xfa\xed\xfe" + target.encode("ascii")
        actual_digest = hashlib.sha256(decoded).hexdigest()
        default_pin = actual_digest if pin_mode == "default" else olb.DEFAULT_KERNELCACHE_PIN
        expected_pin = "" if pin_mode == "none" else actual_digest
        decompressed_entries = []

        def read_range(url, start, end, **kwargs):
            return ipsw[start:end + 1]

        def decompress(args, *, check):
            payload = Path(args[args.index("-i") + 1]).read_bytes()
            decompressed_entries.append(payload.decode("ascii"))
            Path(args[args.index("-o") + 1]).write_bytes(b"\xcf\xfa\xed\xfe" + payload)

        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "kernelcache.decompressed"
            with (patch.object(olb, "DEFAULT_KERNELCACHE_PIN", default_pin),
                  patch.object(olb, "_http_content_length", return_value=len(ipsw)),
                  patch.object(olb, "_http_range", side_effect=read_range),
                  patch.object(olb.subprocess, "run", side_effect=decompress)):
                if not include_target and pin_mode == "default":
                    with self.assertRaisesRegex(RuntimeError, "k114cap"):
                        olb.fetch_apple_kernelcache(
                            out_path=out, ipsw_url="https://example.invalid/fixture.ipsw",
                            expected_sha256=expected_pin,
                        )
                    self.assertFalse(out.exists())
                    self.assertEqual(decompressed_entries, [])
                else:
                    result = olb.fetch_apple_kernelcache(
                        out_path=out, ipsw_url="https://example.invalid/fixture.ipsw",
                        expected_sha256=expected_pin,
                    )
                    self.assertEqual(out.read_bytes(), decoded)
                    self.assertEqual(result["sha256"], actual_digest)
                    self.assertEqual(decompressed_entries, [target])

    def test_default_pin_uses_mac17j_even_when_mac14j_is_first(self) -> None:
        self.fetch(include_target=True)

    def test_default_pin_requires_the_opd2515_kernelcache_entry(self) -> None:
        self.fetch(include_target=False)

    def test_custom_pin_falls_back_when_target_identity_is_absent(self) -> None:
        self.fetch(include_target=False, pin_mode="custom")

    def test_target_metadata_selects_manifest_path_with_custom_or_no_pin(self) -> None:
        for pin_mode in ("custom", "none", "default"):
            with self.subTest(pin_mode=pin_mode):
                self.fetch(include_target=True, pin_mode=pin_mode,
                           target_entry="Firmware/kernelcache.release.mac17j")


if __name__ == "__main__":
    unittest.main()
