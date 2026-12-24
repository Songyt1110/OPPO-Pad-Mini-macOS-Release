#!/usr/bin/env python3
"""OPD2515 PR Hygiene, Safety Redline, and Syntax Checker.

Designed to be safe on untrusted pull requests:
  - Inspects git objects directly (`git diff`, `git show`, `git cat-file`) without
    executing any code from the PR branch.
  - Uses NUL-delimited path output and argument lists (no shell interpolation).
  - Reusable in both GitHub Actions (`.github/workflows/pr-ci.yml`) and the
    local maintainer verification script (`scripts/verify_pr.sh`).

Exit codes:
  0: No blocking errors (warnings may be present).
  1: One or more blocking errors found.
  2: Invocation or git error.
"""

from __future__ import annotations

import argparse
import ast
import json
import re
import subprocess
import sys
from pathlib import Path
from typing import Iterable

ALLOW_MARKER = "pr-hygiene: allow"

FORBIDDEN_PREFIXES = (
    "capture/",
    "inputs/",
    "work/",
    "out/",
    "backup-gpt-orig/",
    "backup-dualboot/",
    "esp-stage/",
    "esp-backup/",
    "vendor-fw-out/",
    ".shngroot-cache/",
    "board/opd2515/.cache/",
)

FORBIDDEN_EXACT = {
    "local.toml",
    "unixnu.local.toml",
}

FORBIDDEN_EXTENSIONS = {
    ".ipsw",
    ".dmg",
    ".pkg",
    ".opdpkg",
    ".macho",
    ".trustcache",
    ".gpuaddon",
    ".mbn",
    ".dtb",
    ".bin",
    ".elf",
    ".fw",
    ".ko",
    ".img",
    ".raw",
    ".dbr",
}

FORBIDDEN_RELEASE_PATTERNS = (
    re.compile(r"(^|/)[^/]*boot\.img(\.zst)?$", re.IGNORECASE),
    re.compile(r"(^|/)[^/]*kernel\.macho(\.[^/]+)?$", re.IGNORECASE),
    re.compile(r"\.(opdpkg|dbr\.zst|img\.zst|trustcache|gpuaddon)$", re.IGNORECASE),
    re.compile(r"(^|/)OPDInputMethod\.app\.tar\.zst$", re.IGNORECASE),
)

FORBIDDEN_VENDOR_REPO_PATTERNS = (
    re.compile(r"(^|/)android_kernel_(?:common_|modules_and_devicetree_)?oppo_sm8845(/|$)", re.IGNORECASE),
    re.compile(r"(^|/)oppo-kernel(/|$)", re.IGNORECASE),
)

GPL_ISOLATED_PREFIXES = (
    "board/opd2515/package/qcom_iris/",
    "scripts/ebpf/",
    "LICENSES/",
    "board/opd2515/patches/",
)

LEGACY_PATCH_DIRS = (
    "board/opd2515/patches/unixnu/",
    "board/opd2515/patches/darwinboot/",
    "board/opd2515/patches/ramblock/",
    "board/opd2515/patches/armsmmu4k/",
    "board/opd2515/patches/xnuprelink/",
    "board/opd2515/patches/adrenometal/",
    "board/opd2515/patches/efisp/",
)

HIGH_RISK_PATHS = (
    ".github/workflows/",
    ".agents/skills/",
    "AGENTS.md",
    "CONTRIBUTING.md",
    "scripts/preflight_audit.py",
    "scripts/check_pr_hygiene.py",
    "scripts/check_pr_policy.py",
    "scripts/setup_build.sh",
    "board/opd2515/board.toml",
    "releases/",
)

C_LIKE_EXTS = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".m", ".mm"}
SPDX_REQUIRED_EXTS = C_LIKE_EXTS | {".swift", ".py", ".sh"}

GATE_C_PREFIXES = (
    "board/",
    "tests/",
    "tools/",
    "scripts/",
    "patches/",
)
GATE_C_EXACT = {
    ".github/workflows/pr-ci.yml",
    ".github/workflows/pr-policy.yml",
}

GATE_C_MACOS_PREFIXES = (
    "tools/tablet/",
)
GATE_C_MACOS_TABLET_EXTS = {
    ".swift",
    ".m",
    ".mm",
    ".h",
    ".hpp",
}
GATE_C_MACOS_EXTS = {
    ".swift",
    ".m",
    ".mm",
}
GATE_C_MACOS_EXACT = {
    ".github/workflows/pr-ci.yml",
    "scripts/preflight_audit.py",
    "scripts/build_ota_manifest.py",
    "scripts/ota_local_build.py",
    "scripts/prepare_esp_upgrade.py",
    "scripts/firmware_pins.py",
    "tests/test_ota_pipeline.py",
    "tests/test_opd_linkd.py",
    "board/opd2515/configs/unixnu.toml.template",
}

RE_SMMU_BYPASS = re.compile(r"\bS2CR\s*\[\s*0\s*\]\s*=\s*0x0*10000\b", re.IGNORECASE)
RE_WEAK_ATTR = re.compile(r"__attribute__\s*\(\s*\(\s*[^)]*\bweak\b[^)]*\)\s*\)")
RE_CTL_HW_DYNAMIC_SYSCTL = re.compile(
    r"(?:&\s*sysctl__hw_children\b|\bSYSCTL_(?:NODE|PROC|INT|UINT|LONG|ULONG|QUAD|UQUAD|STRING|OPAQUE|STRUCT)\s*\(\s*_hw\b)"
)
RE_FASTBOOT_DESTRUCTIVE = re.compile(r"\bfastboot\s+(flash|erase|format)\b")
RE_ADB_BOOTLOADER = re.compile(r"\badb\s+reboot\s+bootloader\b")
RE_RESERVED_MEM = re.compile(
    r"\b(owned_memory_outside_reserved|owned_memory_excluded_ranges)\b|0x(?:D4800000|FC800000|D48D9000)\b",
    re.IGNORECASE,
)
RE_PERSONAL_HOST_PATH = re.compile(r"/Users/(?!macos\b|Shared\b|runner\b)[A-Za-z0-9_.-]+/")
RE_PRIVATE_LAN_IP = re.compile(r"\b192\.168\.\d{1,3}\.\d{1,3}\b")
RE_GPL_SPDX_TOKEN = re.compile(r"\b(?:L?GPL|AGPL)-[23]\.0(?:-only|-or-later|\+)?\b")
RE_PERMISSIVE_OR_DUAL = re.compile(
    r"(?:\bOR\s+\(?(?:BSD-[A-Za-z0-9.-]+|MIT|Apache-2\.0|ISC|0BSD)\b|\b(?:BSD-[A-Za-z0-9.-]+|MIT|Apache-2\.0|ISC|0BSD)\)?\s+OR\b)"
)
RE_LINUX_KERNEL_MACRO = re.compile(r"\b(?:MODULE_LICENSE|EXPORT_SYMBOL_GPL)\s*\(")
RE_HOST_TEST_FILE = re.compile(
    r"^tests/(?:.+_test\.(?:c|cc|cpp|cxx|mm|swift)|test_.+\.py)$"
)
MAX_KERNEL_ARGS_BYTES = 1020

# Logical hardware driver subsystems under board/opd2515/package/ for scope-drift warning
DRIVER_SUBSYSTEM_RULES: tuple[tuple[str, re.Pattern[str]], ...] = (
    ("wifi", re.compile(r"(Wifi|Wpa2|Awdl)", re.IGNORECASE)),
    ("bluetooth", re.compile(r"(Bluetooth|BtProto)", re.IGNORECASE)),
    ("display", re.compile(r"(Dpu|Display|IdleDisplay|FbSnap|Oled)", re.IGNORECASE)),
    ("gpu", re.compile(r"(Gpu|Adreno|Agx)", re.IGNORECASE)),
    ("video", re.compile(r"(Video|qcom_iris|Iris)", re.IGNORECASE)),
    ("camera", re.compile(r"(Camera|Flash|Torch)", re.IGNORECASE)),
    ("sensors", re.compile(r"(Sensor|Orient)", re.IGNORECASE)),
    ("touch", re.compile(r"(Touch|Stylus|PenChg)", re.IGNORECASE)),
    ("kbd", re.compile(r"(Kbd|Keyboard)", re.IGNORECASE)),
    ("audio", re.compile(r"(Audio)", re.IGNORECASE)),
    ("usb", re.compile(r"(Usb|Xhci|Dp|TypeC)", re.IGNORECASE)),
    ("power", re.compile(r"(Power|FastChg|Lpm|Rtc|Pm)", re.IGNORECASE)),
    ("storage", re.compile(r"(Ufs|Storage)", re.IGNORECASE)),
    ("keystore", re.compile(r"(KeyStore)", re.IGNORECASE)),
)

VALID_STEP_PREFIXES = (
    "@fail-regex ",
    "@summary-regex ",
    "@on-fail",
    "@always",
    "wait:",
    "wait?:",
    "assert:",
    "exec:",
    "exec?:",
    "send:",
    "sleep:",
)

MAX_NORMAL_BYTES = 1 * 1024 * 1024  # 1 MiB
MAX_ASSET_BYTES = 5 * 1024 * 1024   # 5 MiB

# Subsystem -> suggested HIL probes (for local maintainer verification only)
PROBE_RULES: list[tuple[re.Pattern[str], list[str]]] = [
    (re.compile(r"(Wifi|Wpa2|Awdl|wifi)", re.IGNORECASE), ["wifi_s1", "wifi_reliability"]),
    (re.compile(r"(Power|Thermal|Battery|FastChg|Sleep|power)", re.IGNORECASE), ["stage7_power"]),
    (re.compile(r"(Display|Dpu|Oled|Backlight|display)", re.IGNORECASE), ["b2_oled_hdr_wifi_ro"]),
    (re.compile(r"(Touch|Kbd|Keyboard|OPDInputMethod|OPDTouchControl|Stylus|Pen|touch|kbd)", re.IGNORECASE), ["touch_multi_s2", "touch_kbd_perf"]),
    (re.compile(r"(Usb|Xhci|usb)", re.IGNORECASE), ["usb_a1_ro"]),
    (re.compile(r"(Video|Iris|video)", re.IGNORECASE), ["video_s1"]),
    (re.compile(r"(Orient|Sensor|orient)", re.IGNORECASE), ["autorotate_s2"]),
    (re.compile(r"(patches/xnu/|setup_build\.sh|board\.toml|Ufs|Rproc|Stage6|Smmu)", re.IGNORECASE), ["unixnu_kernel_regression"]),
]


def _git(repo: Path, args: list[str], binary: bool = False) -> bytes | str:
    proc = subprocess.run(
        ["git", "-C", str(repo), *args],
        capture_output=True,
        check=False,
    )
    if proc.returncode != 0:
        err = proc.stderr.decode("utf-8", errors="replace").strip()
        raise RuntimeError(f"git {' '.join(args)} failed (rc={proc.returncode}): {err}")
    return proc.stdout if binary else proc.stdout.decode("utf-8", errors="replace")


def _ref_exists(repo: Path, ref: str) -> bool:
    proc = subprocess.run(
        ["git", "-C", str(repo), "rev-parse", "--verify", "--quiet", f"{ref}^{{commit}}"],
        capture_output=True,
        check=False,
    )
    return proc.returncode == 0


def _changed_files(repo: Path, base: str, head: str) -> list[tuple[str, str]]:
    """Return list of (status_code, path) for files in base..head."""
    raw = _git(repo, ["diff", "--name-status", "-z", f"{base}..{head}"], binary=True)
    assert isinstance(raw, bytes)
    tokens = [t for t in raw.split(b"\x00") if t]
    out: list[tuple[str, str]] = []
    i = 0
    while i < len(tokens):
        status = tokens[i].decode("utf-8", errors="replace")
        code = status[0]
        if code in ("R", "C") and i + 2 < len(tokens):
            # old_path = tokens[i + 1], new_path = tokens[i + 2]
            new_path = tokens[i + 2].decode("utf-8", errors="surrogateescape")
            out.append((code, new_path))
            i += 3
        elif i + 1 < len(tokens):
            path = tokens[i + 1].decode("utf-8", errors="surrogateescape")
            out.append((code, path))
            i += 2
        else:
            break
    return out


def _blob_size(repo: Path, ref: str, path: str) -> int | None:
    proc = subprocess.run(
        ["git", "-C", str(repo), "cat-file", "-s", f"{ref}:{path}"],
        capture_output=True,
        check=False,
    )
    if proc.returncode != 0:
        return None
    try:
        return int(proc.stdout.strip())
    except ValueError:
        return None


def _blob_bytes(repo: Path, ref: str, path: str) -> bytes | None:
    proc = subprocess.run(
        ["git", "-C", str(repo), "cat-file", "-p", f"{ref}:{path}"],
        capture_output=True,
        check=False,
    )
    if proc.returncode != 0:
        return None
    return proc.stdout


def _iter_added_lines(repo: Path, base: str, head: str, path: str) -> Iterable[tuple[int, str]]:
    proc = subprocess.run(
        ["git", "-C", str(repo), "diff", "-U0", "--no-color", f"{base}..{head}", "--", path],
        capture_output=True,
        check=False,
    )
    if proc.returncode != 0:
        return
    text = proc.stdout.decode("utf-8", errors="replace")
    cur_line = 0
    hunk_re = re.compile(r"^@@ -\d+(?:,\d+)? \+(\d+)(?:,\d+)? @@")
    for raw in text.splitlines():
        if raw.startswith("@@ "):
            m = hunk_re.match(raw)
            if m:
                cur_line = int(m.group(1))
        elif raw.startswith("+") and not raw.startswith("+++"):
            yield cur_line, raw[1:]
            cur_line += 1


def _is_comment_line(path: str, line: str) -> bool:
    s = line.lstrip()
    if not s:
        return True
    ext = Path(path).suffix.lower()
    if ext in (".py", ".sh", ".yml", ".yaml", ".toml"):
        return s.startswith("#")
    if ext in C_LIKE_EXTS or ext == ".swift":
        return s.startswith("//") or s.startswith("/*") or s.startswith("*")
    return False


def _should_skip_redline_content(path: str) -> bool:
    if path == "scripts/check_pr_hygiene.py":
        return True
    if path.startswith("docs/") or path.startswith(".github/ISSUE_TEMPLATE/"):
        return True
    if path.endswith(".md"):
        return True
    if path.startswith("tests/"):
        return True
    return False


def _needs_gate_c(changed: list[tuple[str, str]]) -> bool:
    for _, path in changed:
        if path in GATE_C_EXACT:
            return True
        if path.startswith(GATE_C_PREFIXES) and not path.endswith(".md"):
            return True
    return False


def _path_needs_gate_c_macos(path: str) -> bool:
    """Return True if a single repository path requires the macOS Gate C runner."""
    if path in GATE_C_MACOS_EXACT:
        return True
    if path.endswith(".md"):
        return False
    ext = Path(path).suffix.lower()
    if ext in GATE_C_MACOS_EXTS:
        return True
    if path.startswith(GATE_C_MACOS_PREFIXES):
        return ext in GATE_C_MACOS_TABLET_EXTS
    return False


def _is_portable_py_suite_block(lines: list[str]) -> bool:
    """Return True iff `lines` parse strictly as portable Python test tuple entries."""
    meaningful = [ln for ln in lines if ln.strip() and not ln.lstrip().startswith("#")]
    if not meaningful:
        return True
    try:
        parsed = ast.literal_eval("[\n" + "\n".join(meaningful) + "\n]")
    except (SyntaxError, ValueError):
        return False
    if not isinstance(parsed, list) or not parsed:
        return False
    for entry in parsed:
        if not (isinstance(entry, tuple) and len(entry) == 3):
            return False
        label, test_rel, watched_rels = entry
        if not (isinstance(label, str) and label.startswith("test_")):
            return False
        if not (isinstance(test_rel, str) and test_rel.startswith("tests/test_") and test_rel.endswith(".py")):
            return False
        if not (isinstance(watched_rels, (list, tuple)) and all(isinstance(w, str) for w in watched_rels)):
            return False
        for rel in (test_rel, *watched_rels):
            if _path_needs_gate_c_macos(rel):
                return False
    return True


def _preflight_diff_needs_macos(diff_text: str | None) -> bool:
    """Fail-closed check: skip macOS CI only when preflight_audit.py diff ONLY registers portable Python tests."""
    if not diff_text:
        return True
    hunks: list[tuple[list[str], list[str]]] = []
    added: list[str] = []
    removed: list[str] = []
    in_hunk = False
    for line in diff_text.splitlines():
        if line.startswith("@@ "):
            if in_hunk:
                hunks.append((added, removed))
                added, removed = [], []
            in_hunk = True
            continue
        if not in_hunk:
            continue
        if line.startswith("+") and not line.startswith("+++"):
            added.append(line[1:])
        elif line.startswith("-") and not line.startswith("---"):
            removed.append(line[1:])
    if in_hunk:
        hunks.append((added, removed))
    if not hunks:
        return True

    saw_change = False
    for h_add, h_rem in hunks:
        add_nonempty = [ln for ln in h_add if ln.strip() and not ln.lstrip().startswith("#")]
        rem_nonempty = [ln for ln in h_rem if ln.strip() and not ln.lstrip().startswith("#")]
        if add_nonempty or rem_nonempty:
            saw_change = True
        if not _is_portable_py_suite_block(h_add) or not _is_portable_py_suite_block(h_rem):
            return True
    return not saw_change


def _needs_gate_c_macos(
    changed: list[tuple[str, str]],
    preflight_diff: str | None = None,
) -> bool:
    for _, path in changed:
        if path == "scripts/preflight_audit.py":
            if _preflight_diff_needs_macos(preflight_diff):
                return True
            continue
        if _path_needs_gate_c_macos(path):
            return True
    return False


def _suggest_probes(changed: list[tuple[str, str]]) -> list[str]:
    probes: list[str] = []
    seen: set[str] = set()
    for _, path in changed:
        for pat, names in PROBE_RULES:
            if pat.search(path):
                for name in names:
                    if name not in seen:
                        seen.add(name)
                        probes.append(name)
    if any(p.startswith("board/opd2515/") and not p.endswith(".md") for _, p in changed):
        if "coldboot_b1" not in seen:
            probes.append("coldboot_b1")
    return probes


def _check_python_syntax(path: str, data: bytes) -> str | None:
    try:
        ast.parse(data, filename=path)
    except SyntaxError as exc:
        return f"{path}:{exc.lineno}: Python syntax error: {exc.msg}"
    return None


def _check_shell_syntax(path: str, data: bytes) -> str | None:
    proc = subprocess.run(
        ["bash", "-n"],
        input=data,
        capture_output=True,
        check=False,
    )
    if proc.returncode != 0:
        err = proc.stderr.decode("utf-8", errors="replace").strip().replace("stdin", path)
        return f"{path}: shell syntax error: {err}"
    return None


def _check_probe_steps_syntax(path: str, data: bytes) -> list[str]:
    errs: list[str] = []
    text = data.decode("utf-8", errors="replace")
    non_empty = 0
    for lineno, raw in enumerate(text.splitlines(), 1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        non_empty += 1
        if not any(line.startswith(p) for p in VALID_STEP_PREFIXES):
            errs.append(f"{path}:{lineno}: unrecognized probe directive `{line[:60]}`")
            continue
        if (line.startswith("exec:") or line.startswith("exec?:")) and ":::" in line:
            errs.append(
                f"{path}:{lineno}: `:::` breaks `exec:<cmd>::<regex>::<sec>` parsing "
                "(do not end the regex with `:`)"
            )
    if non_empty == 0:
        errs.append(f"{path}: probe script contains no executable steps")
    return errs


def _is_gpl_isolated_path(path: str) -> bool:
    norm = path.replace("\\", "/")
    return any(norm.startswith(p) for p in GPL_ISOLATED_PREFIXES)


def _is_non_gpl_code_path(path: str) -> bool:
    norm = path.replace("\\", "/")
    if norm == "scripts/check_pr_hygiene.py" or _is_gpl_isolated_path(norm):
        return False
    if Path(norm).suffix.lower() not in SPDX_REQUIRED_EXTS:
        return False
    return norm.startswith(("board/opd2515/package/", "scripts/", "tools/"))


def _is_copyleft_gpl_spdx_line(line: str) -> bool:
    idx = line.find("SPDX-License-Identifier:")
    if idx < 0:
        return False
    expr = line[idx + len("SPDX-License-Identifier:") :]
    expr = re.sub(r"\*/.*$", "", expr).strip()
    if not RE_GPL_SPDX_TOKEN.search(expr):
        return False
    return RE_PERMISSIVE_OR_DUAL.search(expr) is None


def _check_gpl_boundary(path: str, data: bytes) -> str | None:
    """Enforce GPL/vendor-kernel isolation boundary on non-GPL source trees (docs/DEV_WORKFLOW.md §5.1)."""
    if not _is_non_gpl_code_path(path):
        return None
    lines = data.decode("utf-8", errors="replace").splitlines()
    for lineno, line in enumerate(lines[:25], 1):
        if ALLOW_MARKER in line:
            continue
        if _is_copyleft_gpl_spdx_line(line):
            return (
                f"`{path}:{lineno}`: copyleft GPL SPDX header in non-GPL source tree "
                "(only isolated `board/opd2515/package/qcom_iris/` and `scripts/ebpf/` may carry GPL code; "
                "do not paste OPPO/Linux kernel source into BSD-2-Clause-Patent files — see docs/DEV_WORKFLOW.md §5.1)."
            )
    for lineno, line in enumerate(lines, 1):
        if ALLOW_MARKER in line or _is_comment_line(path, line):
            continue
        if RE_LINUX_KERNEL_MACRO.search(line):
            return (
                f"`{path}:{lineno}`: Linux kernel module macro (`MODULE_LICENSE` / `EXPORT_SYMBOL_GPL`) "
                "detected in non-GPL source tree (do not copy-paste stock OPPO/Linux kernel modules — "
                "see docs/DEV_WORKFLOW.md §5.1)."
            )
    return None


def _check_new_source_spdx(path: str, data: bytes) -> str | None:
    """Require SPDX-License-Identifier in the header of newly added source files."""
    if path.startswith("board/opd2515/patches/"):
        return None
    ext = Path(path).suffix.lower()
    if ext not in SPDX_REQUIRED_EXTS:
        return None
    head_text = "\n".join(data.decode("utf-8", errors="replace").splitlines()[:12])
    if ALLOW_MARKER in head_text:
        return None
    if "SPDX-License-Identifier:" not in head_text:
        return (
            f"New source file missing `SPDX-License-Identifier:` in top 12 lines: `{path}` "
            "(e.g. `SPDX-License-Identifier: BSD-2-Clause-Patent`)."
        )
    return None


def _check_registered_host_test(
    path: str,
    test_data: bytes,
    preflight_text: str,
    other_tests_texts: dict[str, str],
) -> str | None:
    """Ensure newly added host tests under tests/ are wired into Gate C (preflight_audit.py)."""
    if not RE_HOST_TEST_FILE.match(path):
        return None
    text = test_data.decode("utf-8", errors="replace")
    if ALLOW_MARKER in "\n".join(text.splitlines()[:15]):
        return None
    fname = Path(path).name
    if fname in preflight_text:
        return None
    # Allow helper test files directly #included by another test file under tests/
    inc_re = re.compile(r'#\s*include\s*[<"]' + re.escape(fname) + r'[>"]')
    for other_path, other_txt in other_tests_texts.items():
        if other_path != path and inc_re.search(other_txt):
            return None
    return (
        f"New host test `{path}` is not registered in `scripts/preflight_audit.py` "
        "(and not `#include`d by another test in `tests/`); wire it into Gate C so CI executes it."
    )


def _detect_driver_subsystems(changed: list[tuple[str, str]]) -> list[str]:
    """Identify distinct hardware driver subsystems touched under board/opd2515/package/."""
    found: list[str] = []
    seen: set[str] = set()
    for _, path in changed:
        norm = path.replace("\\", "/")
        if not norm.startswith("board/opd2515/package/"):
            continue
        rel = norm[len("board/opd2515/package/") :]
        # Skip shared plumbing files that naturally coordinate across subsystems
        if rel in ("Opd2515Stage6.cpp", "Opd2515HwMon.cpp", "Opd2515VfsFw.cpp", "Opd2515VfsFw.h", "Opd2515Rproc.cpp", "Opd2515Rproc.h"):
            continue
        for subsys, pat in DRIVER_SUBSYSTEM_RULES:
            if pat.search(rel):
                if subsys not in seen:
                    seen.add(subsys)
                    found.append(subsys)
                break
    return found


def _check_board_toml_kernel_args(path: str, data: bytes) -> str | None:
    try:
        import tomllib  # Python 3.11+
        parsed = tomllib.loads(data.decode("utf-8", errors="strict"))
    except Exception:
        return None
    # Locate kernel_args list anywhere in top-level or nested sections
    def _find_kargs(obj: object) -> list[str] | None:
        if isinstance(obj, dict):
            if "kernel_args" in obj and isinstance(obj["kernel_args"], list):
                return [str(x) for x in obj["kernel_args"]]
            for v in obj.values():
                found = _find_kargs(v)
                if found is not None:
                    return found
        return None

    kargs = _find_kargs(parsed)
    if not kargs:
        return None
    for tok in kargs:
        m_ar = re.match(r"^opd-autoreset(?:=(.*))?$", tok.strip())
        if m_ar and m_ar.group(1) != "0":
            return (
                f"{path}: `kernel_args` must NEVER enable `{tok}` in board.toml "
                "(opd-autoreset is strictly opt-in for temporary HIL test boot images only)"
            )
    joined = " ".join(kargs)
    nbytes = len(joined.encode("utf-8"))
    if nbytes >= MAX_KERNEL_ARGS_BYTES:
        return (
            f"{path}: joined `kernel_args` length is {nbytes} B (>= {MAX_KERNEL_ARGS_BYTES} B limit; "
            "DarwinBoot CommandLine[1024] aborts with EFI_BAD_BUFFER_SIZE at >= 1023 B — see docs/LESSONS_LEARNED.md L-18)"
        )
    return None


VALID_SUITE_POST_DECODES = {"wifi", "bt", "power", "fastchg", "touch", "video", "general", "auto", "none"}


def _check_probe_suite_syntax(
    path: str,
    data: bytes,
    probe_exists_fn,
) -> list[str]:
    errs: list[str] = []
    probe_count = 0
    for lineno, raw in enumerate(data.decode("utf-8", errors="replace").splitlines(), 1):
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        if s.startswith("@description "):
            continue
        if s.startswith("@post-decode "):
            mode = s[len("@post-decode "):].strip()
            if mode not in VALID_SUITE_POST_DECODES:
                errs.append(f"{path}:{lineno}: invalid @post-decode `{mode}` (expected one of {sorted(VALID_SUITE_POST_DECODES)})")
            continue
        if s.startswith("@"):
            errs.append(f"{path}:{lineno}: unknown suite directive `{s}`")
            continue
        probe_count += 1
        stem = s[:-6] if s.endswith(".steps") else s
        probe_rel = f"scripts/probes/{stem}.steps"
        if not probe_exists_fn(probe_rel):
            errs.append(f"{path}:{lineno}: referenced probe `{probe_rel}` does not exist in HEAD")
    if probe_count == 0:
        errs.append(f"{path}: suite contains 0 probes (must list at least one probe)")
    return errs


def main() -> int:
    ap = argparse.ArgumentParser(description="OPD2515 PR hygiene, redline, and syntax checker")
    ap.add_argument("--repo", type=Path, default=Path(__file__).resolve().parent.parent, help="Git repository root")
    ap.add_argument("--base", default="origin/main", help="Base git ref (default: origin/main)")
    ap.add_argument("--head", default="HEAD", help="Head git ref (default: HEAD)")
    ap.add_argument("--markdown", action="store_true", help="Emit Markdown summary")
    ap.add_argument("--json", dest="as_json", action="store_true", help="Emit JSON summary")
    ap.add_argument("--github-output", type=Path, default=None, help="Write outputs (run_gate_c) to GITHUB_OUTPUT file")
    args = ap.parse_args()

    repo = args.repo.resolve()
    if not _ref_exists(repo, args.base):
        print(f"ERROR: base ref '{args.base}' not found in {repo}", file=sys.stderr)
        return 2
    if not _ref_exists(repo, args.head):
        print(f"ERROR: head ref '{args.head}' not found in {repo}", file=sys.stderr)
        return 2

    try:
        changed = _changed_files(repo, args.base, args.head)
    except RuntimeError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    errors: list[str] = []
    warnings: list[str] = []
    high_risk_hits: list[str] = []

    # Lazily loaded head blobs for orphan host-test registration check
    preflight_text_cache: str | None = None
    tests_texts_cache: dict[str, str] | None = None

    for status, path in changed:
        norm = path.replace("\\", "/")
        is_deleted = status == "D"

        # 1. Forbidden paths & extensions (only when file exists in head)
        if not is_deleted:
            if norm in FORBIDDEN_EXACT or any(norm.startswith(p) for p in FORBIDDEN_PREFIXES):
                errors.append(f"Forbidden proprietary/workspace path committed: `{norm}`")
                continue

            if any(pat.search(norm) for pat in FORBIDDEN_VENDOR_REPO_PATTERNS):
                errors.append(
                    f"Forbidden vendor/OPPO reference kernel repository path committed: `{norm}` "
                    "(keep OPPO SM8845P reference repos under gitignored `capture/oppo-kernel/` only — "
                    "see docs/DEV_WORKFLOW.md §5.1)."
                )
                continue

            if any(norm.startswith(p) for p in LEGACY_PATCH_DIRS):
                errors.append(
                    f"Legacy submodule patch directory is forbidden (`{norm}`). "
                    "Submit PRs to the corresponding `GuangYiDing/*` fork `opd2515` branch instead."
                )

            ext = Path(norm).suffix.lower()
            if ext in FORBIDDEN_EXTENSIONS:
                errors.append(f"Forbidden binary/proprietary file extension: `{norm}`")
            elif any(pat.search(norm) for pat in FORBIDDEN_RELEASE_PATTERNS):
                errors.append(
                    f"Forbidden prebuilt kernel/boot/seed/proprietary archive: `{norm}` "
                    "(only open-source EFI & original companion kits may live under `releases/`)"
                )
            elif ext == ".zst" and not norm.startswith("releases/companion/"):
                errors.append(
                    f"Compressed `.zst` artifact outside `releases/companion/` is forbidden: `{norm}`"
                )

            # 2. File size check
            sz = _blob_size(repo, args.head, norm)
            if sz is not None:
                if norm.startswith("assets/"):
                    if sz > MAX_ASSET_BYTES:
                        errors.append(f"Asset exceeds 5 MiB limit ({sz // 1024} KiB): `{norm}`")
                elif not norm.startswith("releases/"):
                    if sz > MAX_NORMAL_BYTES:
                        errors.append(f"File exceeds 1 MiB limit ({sz // 1024} KiB): `{norm}`")

        # 3. High-risk path highlight
        if any(norm == hp or norm.startswith(hp) for hp in HIGH_RISK_PATHS) or (
            norm.startswith("board/opd2515/configs/") and norm.endswith(".pins")
        ):
            high_risk_hits.append(norm)
            warnings.append(f"High-risk path modified (requires careful maintainer review): `{norm}`")

        if is_deleted:
            continue

        # 4. Added-line redline scan
        if not _should_skip_redline_content(norm):
            ext = Path(norm).suffix.lower()
            is_script = ext in (".sh", ".py") or norm.startswith("scripts/")
            is_board_code = norm.startswith("board/opd2515/") and ext in C_LIKE_EXTS

            for lineno, line in _iter_added_lines(repo, args.base, args.head, norm):
                if ALLOW_MARKER in line:
                    continue
                if RE_SMMU_BYPASS.search(line) and not _is_comment_line(norm, line):
                    errors.append(
                        f"`{norm}:{lineno}`: forbidden SMMU bypass write `S2CR[0] = 0x10000` "
                        "(causes immediate SoC reset)."
                    )
                if is_board_code and RE_WEAK_ATTR.search(line) and not _is_comment_line(norm, line):
                    errors.append(
                        f"`{norm}:{lineno}`: forbidden `__attribute__((weak))` in board/kernel code "
                        "(use `visibility(\"hidden\")` static resolution instead)."
                    )
                if is_board_code and RE_CTL_HW_DYNAMIC_SYSCTL.search(line) and not _is_comment_line(norm, line):
                    errors.append(
                        f"`{norm}:{lineno}`: forbidden dynamic sysctl under read-only `CTL_HW` "
                        "(attach dynamic sysctls under `sysctl__kern_children` / `kern.opd2515.*` — see docs/LESSONS_LEARNED.md L-12)."
                    )
                if is_script and not _is_comment_line(norm, line):
                    if RE_FASTBOOT_DESTRUCTIVE.search(line):
                        errors.append(
                            f"`{norm}:{lineno}`: destructive `fastboot flash/erase/format` detected in script "
                            "(only memory-only `fastboot boot` is allowed)."
                        )
                    if RE_ADB_BOOTLOADER.search(line):
                        errors.append(
                            f"`{norm}:{lineno}`: `adb reboot bootloader` enters stock ABL Fastboot, not GBL."
                        )
                if RE_RESERVED_MEM.search(line) and not _is_comment_line(norm, line):
                    warnings.append(
                        f"`{norm}:{lineno}`: touches reserved UEFI/splash memory boundary — verify manually."
                    )
                if RE_PERSONAL_HOST_PATH.search(line):
                    errors.append(
                        f"`{norm}:{lineno}`: personal host path `/Users/<name>/` detected "
                        "(redact to a placeholder or relative path; tablet `/Users/macos/` is allowed)."
                    )
                if RE_PRIVATE_LAN_IP.search(line):
                    warnings.append(
                        f"`{norm}:{lineno}`: private LAN IP `192.168.x.x` detected — "
                        "replace with `<pad-ip>` or RFC 5737 `192.0.2.x` if this is a personal address."
                    )

        # 5. Syntax & structural checks (read-only, never executes code)
        ext = Path(norm).suffix.lower()
        head_blob: bytes | None = None
        if _is_non_gpl_code_path(norm):
            head_blob = _blob_bytes(repo, args.head, norm)
            if head_blob is not None:
                gpl_err = _check_gpl_boundary(norm, head_blob)
                if gpl_err:
                    errors.append(gpl_err)

        if status == "A" and (ext in SPDX_REQUIRED_EXTS or RE_HOST_TEST_FILE.match(norm)):
            if head_blob is None:
                head_blob = _blob_bytes(repo, args.head, norm)
            if head_blob is not None:
                spdx_err = _check_new_source_spdx(norm, head_blob)
                if spdx_err:
                    errors.append(spdx_err)
                if RE_HOST_TEST_FILE.match(norm):
                    if preflight_text_cache is None:
                        pf_bytes = _blob_bytes(repo, args.head, "scripts/preflight_audit.py")
                        preflight_text_cache = pf_bytes.decode("utf-8", errors="replace") if pf_bytes else ""
                    if tests_texts_cache is None:
                        tests_texts_cache = {}
                        try:
                            ls_out = _git(repo, ["ls-tree", "-r", "--name-only", args.head, "tests/"])
                            assert isinstance(ls_out, str)
                            for tp in ls_out.splitlines():
                                if Path(tp).suffix.lower() in C_LIKE_EXTS:
                                    tb = _blob_bytes(repo, args.head, tp)
                                    if tb is not None:
                                        tests_texts_cache[tp] = tb.decode("utf-8", errors="replace")
                        except RuntimeError:
                            pass
                    orphan_err = _check_registered_host_test(
                        norm, head_blob, preflight_text_cache, tests_texts_cache
                    )
                    if orphan_err:
                        errors.append(orphan_err)

        if ext == ".py":
            data = head_blob if head_blob is not None else _blob_bytes(repo, args.head, norm)
            if data is not None:
                err = _check_python_syntax(norm, data)
                if err:
                    errors.append(err)
        elif ext == ".sh":
            data = head_blob if head_blob is not None else _blob_bytes(repo, args.head, norm)
            if data is not None:
                err = _check_shell_syntax(norm, data)
                if err:
                    errors.append(err)
        elif norm.startswith("scripts/probes/") and ext == ".steps":
            data = _blob_bytes(repo, args.head, norm)
            if data is not None:
                errors.extend(_check_probe_steps_syntax(norm, data))
        elif norm.startswith("scripts/probes/suites/") and ext == ".suite":
            data = _blob_bytes(repo, args.head, norm)
            if data is not None:
                errors.extend(
                    _check_probe_suite_syntax(
                        norm,
                        data,
                        lambda rel: _blob_bytes(repo, args.head, rel) is not None,
                    )
                )
        elif norm == "board/opd2515/board.toml":
            data = _blob_bytes(repo, args.head, norm)
            if data is not None:
                err = _check_board_toml_kernel_args(norm, data)
                if err:
                    errors.append(err)

    touched_subsystems = _detect_driver_subsystems(changed)
    if len(touched_subsystems) >= 3:
        warnings.append(
            f"Single PR touches {len(touched_subsystems)} distinct hardware driver subsystems "
            f"({', '.join(f'`{s}`' for s in touched_subsystems)}) — verify Single-PR Single-Responsibility "
            "and ensure no unrelated edits were bundled."
        )

    run_gate_c = _needs_gate_c(changed)
    preflight_diff: str | None = None
    if any(p == "scripts/preflight_audit.py" for _, p in changed):
        try:
            raw_diff = _git(repo, ["diff", "-U0", f"{args.base}..{args.head}", "--", "scripts/preflight_audit.py"])
            assert isinstance(raw_diff, str)
            preflight_diff = raw_diff
        except RuntimeError:
            preflight_diff = None
    run_gate_c_macos = _needs_gate_c_macos(changed, preflight_diff=preflight_diff)
    probes = _suggest_probes(changed)

    if args.github_output is not None:
        with args.github_output.open("a", encoding="utf-8") as fh:
            fh.write(f"run_gate_c={'true' if run_gate_c else 'false'}\n")
            fh.write(f"run_gate_c_macos={'true' if run_gate_c_macos else 'false'}\n")
            fh.write(f"changed_count={len(changed)}\n")
            fh.write(f"warning_count={len(warnings)}\n")
            fh.write(f"high_risk={'true' if high_risk_hits else 'false'}\n")

    if args.as_json:
        print(
            json.dumps(
                {
                    "base": args.base,
                    "head": args.head,
                    "changed_files": [{"status": s, "path": p} for s, p in changed],
                    "run_gate_c": run_gate_c,
                    "run_gate_c_macos": run_gate_c_macos,
                    "high_risk_hits": high_risk_hits,
                    "suggested_probes": probes,
                    "warnings": warnings,
                    "errors": errors,
                    "ok": len(errors) == 0,
                },
                indent=2,
                ensure_ascii=False,
            )
        )
    elif args.markdown:
        status_badge = "PASS" if not errors else "FAIL"
        print(f"### PR Hygiene & Redline Check: **{status_badge}**")
        print()
        print(f"- Changed files: `{len(changed)}`")
        if run_gate_c:
            gate_scope = (
                "Linux + macOS (Swift/OTA touched; skipped while Draft unless labeled `run-macos-ci`)"
                if run_gate_c_macos
                else "Linux fast-path only (no Swift/macOS files touched)"
            )
        else:
            gate_scope = "no (docs/non-code only)"
        print(f"- Gate C required: `{gate_scope}`")
        if probes:
            print(f"- Suggested local HIL probes: {', '.join(f'`{p}`' for p in probes)}")
        if high_risk_hits:
            print(f"- High-risk paths touched: {', '.join(f'`{p}`' for p in high_risk_hits)}")
        if errors:
            print()
            print("#### Blocking Errors")
            for e in errors:
                print(f"- [FAIL] {e}")
        if warnings:
            print()
            print("#### Warnings (Manual Review)")
            for w in warnings:
                print(f"- [WARN] {w}")
    else:
        print(f"[PR Hygiene] base={args.base} head={args.head} changed={len(changed)} run_gate_c={run_gate_c}")
        if probes:
            print(f"[PR Hygiene] suggested local HIL probes: {', '.join(probes)}")
        for w in warnings:
            print(f"  WARN: {w}")
        for e in errors:
            print(f"  ERROR: {e}")
        if errors:
            print(f"[PR Hygiene] FAILED ({len(errors)} error(s), {len(warnings)} warning(s))")
        else:
            print(f"[PR Hygiene] PASSED (0 errors, {len(warnings)} warning(s))")

    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
