#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""OPD2515 Automatic Issue & PR Assignee Router.

Routes new/updated GitHub issues and pull requests to domain owners based on
changed file paths (for PRs), conventional commit scopes, area labels /
`opd2515-report` metadata, and cleaned title/body keywords:

  - Songyt1110:
      Deep sleep / wake (LPM, S2Idle, suspend/resume, ULPS, dark standby),
      CPU/GPU performance & thermal scheduling (DCVS, IFPC, governor, AMP/edge
      scheduler, cpufreq, DDR QoS), and GPU core drivers (AGX, Adreno 829,
      GMU, Gen8, AdrenoMetal / GPU firmware).
  - GuangYiDing:
      Apple ecosystem integration (AirDrop / AWDL, Continuity / Handoff /
      Sidecar / Universal Clipboard / Universal Control / iPhone Mirroring,
      AirPlay / AirPods, Apple ID / iCloud / App Store / iMessage / FaceTime /
      Find My / Siri, Keychain / AppleKeyStore / AKS, /Library/Apple).

Security design:
  - Pure standard-library static metadata analyzer; never executes untrusted
    code and never touches PR head commits.
  - Strips boilerplate template sections, HTML comments, unchecked checklists,
    fenced log blocks, and `SUMMARY.md` telemetry dumps before keyword matching
    so standard bug/PR templates never trigger false positives.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Any

ASSIGNEE_SLEEP_PERF_GPU = "Songyt1110"
ASSIGNEE_APPLE_ECOSYSTEM = "GuangYiDing"

# ---------------------------------------------------------------------------
# File path rules (high-precision signals for PRs)
# ---------------------------------------------------------------------------

SLEEP_PERF_GPU_FILE_PATTERNS: tuple[re.Pattern[str], ...] = (
    # Deep sleep / wake / LPM
    re.compile(r"^board/opd2515/package/Opd2515Lpm(\.|Proto\.h)"),
    re.compile(r"^board/opd2515/patches/xnu/0013-opd2515-cpu-idle-helper\.patch$"),
    re.compile(r"^board/opd2515/patches/xnu/0014-opd2515-psci-cpu-idle\.patch$"),
    re.compile(r"^board/opd2515/patches/xnu/0032-opd2515-usbcon-host-suspend-and-pm\.patch$"),
    re.compile(r"^tests/lpm_host_test\.cpp$"),
    # CPU / GPU performance & thermal scheduling
    re.compile(r"^board/opd2515/package/Opd2515ThermalPower\.cpp$"),
    re.compile(r"^board/opd2515/patches/xnu/0033-opd2515-arm64-amp-edge-scheduler\.patch$"),
    re.compile(r"^board/opd2515/patches/xnu/0034-opd2515-ufs-ddr-qos-guard\.patch$"),
    re.compile(r"^board/opd2515/patches/xnu/0042-opd2515-hide-zero-cpu-frequency-sysctls\.patch$"),
    re.compile(r"^tests/power_thermal_sim_host_test\.cpp$"),
    re.compile(r"^scripts/(sweep_power_matrix|nightly_thermal_battery)\.py$"),
    # GPU core driver (AGX / Adreno 829 / GMU / Gen8)
    re.compile(r"^board/opd2515/package/Opd2515Agx(Accelerator\.cpp|BoHold\.h)$"),
    re.compile(r"^board/opd2515/package/Opd2515GpuProbe\.cpp$"),
    re.compile(r"^board/opd2515/package/Opd2515Gen8Regs\.h$"),
    re.compile(r"^board/opd2515/configs/gpu-firmware\.pins$"),
    re.compile(r"^board/opd2515/configs/NativeAdrenoMetal\.primelist$"),
    re.compile(r"^board/opd2515/patches/xnu/0029-upstream-macos-gpu-bundles-sandbox-map\.patch$"),
    re.compile(r"^tests/agx_bo_hold_host_test\.cpp$"),
)

APPLE_ECOSYSTEM_FILE_PATTERNS: tuple[re.Pattern[str], ...] = (
    # AirDrop / AWDL / Wi-Fi P2P
    re.compile(r"^board/opd2515/package/Opd2515(WifiAwdl|AwdlProto)"),
    re.compile(r"^board/opd2515/patches/xnu/0015-opd2515-awdl-allow-wifip2pd\.patch$"),
    re.compile(r"^tests/awdl_host_test\.cpp$"),
    # Keychain / AppleKeyStore (AKS) / Apple ID identity
    re.compile(r"^board/opd2515/package/(KeyStoreProbe\.cpp|Opd2515KeyStore\w+\.(h|cpp))$"),
    re.compile(r"^tests/keystore_(config|state|token|refkey)_host_test\.cpp$"),
    # Apple system ecosystem materialization
    re.compile(r"^tools/tablet/opd-materialize-library-apple\.sh$"),
)

# ---------------------------------------------------------------------------
# Conventional PR scope tokens & labels
# ---------------------------------------------------------------------------

CONVENTIONAL_SCOPE_RE = re.compile(
    r"^(?:feat|fix|perf|refactor|docs|test|chore|ci|build|revert|style|ota)\(([^)]+)\)!?:",
    re.IGNORECASE,
)

SLEEP_PERF_GPU_SCOPES = {
    "gpu",
    "agx",
    "adreno",
    "gmu",
    "gen8",
    "lpm",
    "sleep",
    "suspend",
    "wake",
    "wakeup",
    "pm",
    "sched",
    "scheduler",
    "governor",
    "cpufreq",
    "dcvs",
    "ifpc",
    "thermal",
    "ulps",
}

APPLE_ECOSYSTEM_SCOPES = {
    "awdl",
    "airdrop",
    "airplay",
    "airpods",
    "apple",
    "appleid",
    "apple-id",
    "icloud",
    "ecosystem",
    "continuity",
    "handoff",
    "sidecar",
    "keychain",
    "keystore",
    "aks",
    "imessage",
    "facetime",
    "appstore",
}

SLEEP_PERF_GPU_LABELS = {
    "area:gpu",
    "area:sleep",
    "area:perf",
    "area:thermal",
    "area:lpm",
}

APPLE_ECOSYSTEM_LABELS = {
    "area:apple-ecosystem",
    "area:airdrop",
    "area:awdl",
    "area:icloud",
    "area:appleid",
    "area:continuity",
}

# ---------------------------------------------------------------------------
# Keyword patterns (applied to title + cleaned user description only)
# ---------------------------------------------------------------------------

SLEEP_PERF_GPU_PATTERNS: tuple[tuple[str, re.Pattern[str]], ...] = (
    # Deep sleep / wake / standby
    (
        "sleep_wake_zh",
        re.compile(
            r"(?:深度睡眠|深睡|系统休眠|息屏休眠|真息屏|合盖休眠|休眠唤醒|睡眠唤醒"
            r"|无法唤醒|唤醒失败|睡死|假死唤醒|熄屏待机|息屏待机|息屏耗电|待机耗电|双击唤醒|轻点唤醒)"
        ),
    ),
    (
        "sleep_wake_en",
        re.compile(
            r"(?:\bdeep\s*sleep\b|\bsystem\s+sleep\b|\bdark\s+standby\b|\bs2idle\b"
            r"|\bsuspend(?:/|\s+and\s+|\s*&\s*)resume\b|\b(?:suspend|resume|wake|wakeup)\s+(?:fail|hang|panic|bug|issue|crash|broken|loop|black\s*screen)"
            r"|\btap[- ]to[- ]wake\b|\bwake\s+from\s+sleep\b|\bauto[- ]hibern8\b|\bhibern8\b"
            r"|\blpm\b|\bpsci\s+(?:cpu\s+)?idle\b|\bc4\s*/\s*cl5\b|\bss3\b|\b(?:aosd|cxsd|cxpc)\b"
            r"|\boled\s+ulps\b|\bdpu\s+ulps\b|\bdsi\s+ulps\b)",
            re.IGNORECASE,
        ),
    ),
    # CPU / GPU performance & thermal scheduling
    (
        "perf_sched_zh",
        re.compile(
            r"(?:(?:cpu|gpu|核心|性能|大小核|温控|功耗)\s*(?:调度|调频|降频|锁频|变频|频点)"
            r"|性能调度|调度器|温控墙|过热降频|大小核调度|大核调度|小核调度|能效调度)"
        ),
    ),
    (
        "perf_sched_en",
        re.compile(
            r"(?:\bgpu[_ ]?dcvs\b|\bgpu[_ ]?ifpc\b|\bdcvs\b|\bifpc\b|\bfreq[_ ]?gov(?:ernor)?\b"
            r"|\bcpu\s*freq\b|\bcpufreq\b|\bcpu\s+(?:governor|scheduler|frequency|throttl\w*|p-?state|idle)\b"
            r"|\bgpu\s+(?:governor|scheduler|frequency|throttl\w*|acd|clock|dcvs|ifpc)\b"
            r"|\bamp\s+(?:edge\s+)?scheduler\b|\bedge\s+scheduler\b|\bthermal\s+(?:throttl\w*|governor|sched\w*)\b"
            r"|\bddr[_ ]?(?:auto|qos)\b|\b(?:eppc|cpucp|perflock|pmgr)\b)",
            re.IGNORECASE,
        ),
    ),
    # GPU core driver
    (
        "gpu_driver_zh",
        re.compile(
            r"(?:gpu\s*(?:核心|驱动|内核|固件|挂死|卡死|崩溃|复位|重置|花屏|报错|fault|hang|reset|panic)"
            r"|显卡驱动|图形驱动|渲染驱动|metal\s*驱动)",
            re.IGNORECASE,
        ),
    ),
    (
        "gpu_driver_en",
        re.compile(
            r"(?:\badreno\s*829\b|\badreno\b|\bagx\b|\bopd2515agx\b|\bopd2515gpu\b"
            r"|\bioaccelerator\b|\bgmu(?:_fw)?\b|\bkgsl\b|\bgen8\s+regs?\b|\bzap[_ ]shader\b"
            r"|\bgpu\s+(?:driver|core|firmware|fault|hang|reset|wedge|panic|mmu|smmu|bo\s*hold|ring|submit|command\s*buffer)\b"
            r"|\bbo[_ ]hold\b|\bfreedreno\b|\bmesa\s+ir3\b|\bir3\s+salu\b)",
            re.IGNORECASE,
        ),
    ),
)

# Terms that are strong signals in titles, but noisy when casually mentioned in long bodies
SLEEP_PERF_GPU_TITLE_ONLY_PATTERNS: tuple[tuple[str, re.Pattern[str]], ...] = (
    ("title_sleep_gpu", re.compile(r"(?:\bulps\b|\badrenometal\b)", re.IGNORECASE)),
)

APPLE_ECOSYSTEM_PATTERNS: tuple[tuple[str, re.Pattern[str]], ...] = (
    (
        "apple_eco_zh",
        re.compile(
            r"(?:苹果生态|隔空投送|隔空播放|隔空打印|连续互通|通用剪贴板|通用控制|随航|接力"
            r"|iphone\s*镜像|查找我的|苹果账号|苹果账户|钥匙串|苹果\s*id|apple\s*生态)",
            re.IGNORECASE,
        ),
    ),
    (
        "apple_eco_en",
        re.compile(
            r"(?:\bairdrop\b|\bawdl\b|\bwifip2pd\b|\bairplay\b|\bairprint\b"
            r"|\bapple\s*id\b|\bappleid\b|\bicloud(?:\s+drive)?\b|\bapp\s*store\b|\bappstore\b"
            r"|\bimessage\b|\bfacetime\b|\bfind\s*my\b|\bapple\s+intelligence\b"
            r"|\bapple\s+(?:music|pay|watch\s+unlock|ecosystem|account|services?|handoff)\b"
            r"|\bcontinuity(?:\s+handoff)?\b|\bsidecar\b|\buniversal\s+(?:clipboard|control)\b"
            r"|\biphone\s+(?:mirroring|hotspot)\b|\binstant\s+hotspot\b"
            r"|\bkeychain\b|\bapplekeystore\b|\baks\b|\bfairplay\b"
            r"|\b(?:sharingd|rapportd|identityservicesd|apsd|akd|cloudd)\b"
            r"|/library/apple\b)",
            re.IGNORECASE,
        ),
    ),
)

APPLE_ECOSYSTEM_TITLE_ONLY_PATTERNS: tuple[tuple[str, re.Pattern[str]], ...] = (
    (
        "title_apple_eco",
        re.compile(r"(?:\bsiri\b|\bairpods\b|\bapple\s+handoff\b)", re.IGNORECASE),
    ),
)

# ---------------------------------------------------------------------------
# Boilerplate & telemetry stripping helpers
# ---------------------------------------------------------------------------

REPORT_META_RE = re.compile(r"<!--\s*opd2515-report:\s*v1([\s\S]*?)-->")
HTML_COMMENT_RE = re.compile(r"<!--[\s\S]*?-->")
FENCED_CODE_RE = re.compile(r"```[\s\S]*?```")
UNCHECKED_BOX_RE = re.compile(r"^\s*[-*]\s*\[\s\]\s*.*$", re.MULTILINE)

# PR template trailing sections and fork-repo boilerplate callout
PR_TRAILING_BOILERPLATE_RE = re.compile(
    r"^##\s*(?:专项质量门禁|提交前强制检查|Mandatory Checklist)\b[\s\S]*$",
    re.MULTILINE,
)
PR_FORK_CALLOUT_RE = re.compile(
    r"^>\s*\*\*涉及\s*7\s*个独立\s*Fork\s*仓时必填\*\*[\s\S]*?(?=\n\s*\n|\Z)",
    re.MULTILINE,
)

# Issue form sections that contain diagnostic dumps / fixed boilerplate
ISSUE_SKIP_HEADINGS = (
    "粘贴 summary.md 摘要",
    "提交前确认",
    "原厂 coloros 固件版本",
    "release 版本、构建指纹与机型规格",
)


def extract_report_metadata(body: str) -> dict[str, str]:
    """Parse machine-readable `<!-- opd2515-report: v1 ... -->` metadata."""
    meta: dict[str, str] = {}
    m = REPORT_META_RE.search(body or "")
    if not m:
        return meta
    for raw in m.group(1).splitlines():
        kv = re.match(r"^\s*([a-z0-9_]+)\s*:\s*(.+?)\s*$", raw, re.IGNORECASE)
        if kv:
            meta[kv.group(1).lower()] = kv.group(2).strip().lower()
    return meta


def clean_body_for_matching(body: str, kind: str) -> str:
    """Strip template boilerplate, comments, unchecked items, and raw log blocks."""
    if not body:
        return ""
    text = HTML_COMMENT_RE.sub("\n", body)
    text = FENCED_CODE_RE.sub("\n", text)

    if kind == "pr":
        text = PR_TRAILING_BOILERPLATE_RE.sub("", text)
        text = PR_FORK_CALLOUT_RE.sub("", text)
        # Drop placeholder verification checklist lines that mention unrelated tools/subsystems
        text = UNCHECKED_BOX_RE.sub("", text)
    else:
        text = UNCHECKED_BOX_RE.sub("", text)
        # If structured GitHub Issue Form headings exist, drop raw summary/confirmation sections
        sections = re.split(r"(?m)^###\s+", text)
        if len(sections) > 1:
            kept: list[str] = [sections[0]]
            for sec in sections[1:]:
                first_line = sec.splitlines()[0].strip().lower() if sec.splitlines() else ""
                if any(h in first_line for h in ISSUE_SKIP_HEADINGS):
                    continue
                kept.append("### " + sec)
            text = "\n".join(kept)

    # Drop dense telemetry key=value lines (e.g. "gpu_dcvs=1 gpu_ifpc=1 smmu_err=0")
    cleaned_lines: list[str] = []
    for line in text.splitlines():
        if len(re.findall(r"\b[a-z0-9_]+=[a-z0-9_.-]+\b", line, re.IGNORECASE)) >= 3:
            continue
        cleaned_lines.append(line)
    return "\n".join(cleaned_lines)


def extract_conventional_scopes(title: str) -> list[str]:
    """Extract comma/slash-separated scopes from a Conventional Commit title."""
    m = CONVENTIONAL_SCOPE_RE.match((title or "").strip())
    if not m:
        return []
    raw_scope = m.group(1)
    return [tok.strip().lower() for tok in re.split(r"[,/\s+]+", raw_scope) if tok.strip()]


def evaluate_auto_assign(
    *,
    kind: str,
    title: str,
    body: str,
    labels: list[str] | None = None,
    changed_files: list[str] | None = None,
    existing_assignees: list[str] | None = None,
    event_action: str = "opened",
) -> dict[str, Any]:
    """Compute target assignees and human-readable match reasons."""
    kind_norm = kind.lower().strip()
    if kind_norm not in ("issue", "pr"):
        raise ValueError(f"Unsupported kind: {kind!r}")

    label_set = {lbl.strip().lower() for lbl in (labels or []) if lbl and lbl.strip()}
    files = [f.strip() for f in (changed_files or []) if f and f.strip()]
    existing = [a.strip() for a in (existing_assignees or []) if a and a.strip()]
    existing_lower = {a.lower() for a in existing}

    meta = extract_report_metadata(body) if kind_norm == "issue" else {}
    topic = meta.get("topic", "")
    scopes = extract_conventional_scopes(title) if kind_norm == "pr" else []

    cleaned_body = clean_body_for_matching(body, kind_norm)
    title_and_body = f"{title or ''}\n{cleaned_body}"

    sleep_gpu_reasons: list[str] = []
    apple_reasons: list[str] = []

    # 1. File path matching (PRs)
    if kind_norm == "pr":
        for path in files:
            if any(p.search(path) for p in SLEEP_PERF_GPU_FILE_PATTERNS):
                sleep_gpu_reasons.append(f"file:{path}")
            if any(p.search(path) for p in APPLE_ECOSYSTEM_FILE_PATTERNS):
                apple_reasons.append(f"file:{path}")

    # 2. Conventional PR scopes
    for sc in scopes:
        if sc in SLEEP_PERF_GPU_SCOPES:
            sleep_gpu_reasons.append(f"scope:{sc}")
        if sc in APPLE_ECOSYSTEM_SCOPES:
            apple_reasons.append(f"scope:{sc}")

    # 3. Labels & opd2515-report topic metadata
    if topic == "gpu":
        sleep_gpu_reasons.append("report_topic:gpu")
    for lbl in sorted(label_set):
        if lbl in SLEEP_PERF_GPU_LABELS:
            sleep_gpu_reasons.append(f"label:{lbl}")
        if lbl in APPLE_ECOSYSTEM_LABELS:
            apple_reasons.append(f"label:{lbl}")

    # 4. Title & cleaned body keyword matching
    for rule_name, pat in SLEEP_PERF_GPU_PATTERNS:
        m = pat.search(title_and_body)
        if m:
            sleep_gpu_reasons.append(f"keyword:{rule_name}({m.group(0).strip()})")
    for rule_name, pat in SLEEP_PERF_GPU_TITLE_ONLY_PATTERNS:
        m = pat.search(title or "")
        if m:
            sleep_gpu_reasons.append(f"keyword:{rule_name}({m.group(0).strip()})")

    for rule_name, pat in APPLE_ECOSYSTEM_PATTERNS:
        m = pat.search(title_and_body)
        if m:
            apple_reasons.append(f"keyword:{rule_name}({m.group(0).strip()})")
    for rule_name, pat in APPLE_ECOSYSTEM_TITLE_ONLY_PATTERNS:
        m = pat.search(title or "")
        if m:
            apple_reasons.append(f"keyword:{rule_name}({m.group(0).strip()})")

    matched_rules: list[dict[str, Any]] = []
    desired: list[str] = []

    if sleep_gpu_reasons:
        desired.append(ASSIGNEE_SLEEP_PERF_GPU)
        matched_rules.append(
            {
                "assignee": ASSIGNEE_SLEEP_PERF_GPU,
                "domain": "sleep_wake_perf_gpu",
                "reasons": sleep_gpu_reasons[:8],
            }
        )

    if apple_reasons:
        desired.append(ASSIGNEE_APPLE_ECOSYSTEM)
        matched_rules.append(
            {
                "assignee": ASSIGNEE_APPLE_ECOSYSTEM,
                "domain": "apple_ecosystem",
                "reasons": apple_reasons[:8],
            }
        )

    # Respect manual reassignment: on `edited`/`synchronize`, only auto-assign
    # if no assignees are currently set. On `opened`/`reopened`, add any missing
    # matched assignees without removing existing ones.
    action_norm = (event_action or "opened").strip().lower()
    if action_norm in ("opened", "reopened"):
        assignees_to_add = [a for a in desired if a.lower() not in existing_lower]
    elif not existing:
        assignees_to_add = list(desired)
    else:
        assignees_to_add = []

    return {
        "kind": kind_norm,
        "event_action": action_norm,
        "desired_assignees": desired,
        "assignees_to_add": assignees_to_add,
        "matched_rules": matched_rules,
        "should_assign": len(assignees_to_add) > 0,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Evaluate OPD2515 auto-assignment rules")
    parser.add_argument("--kind", required=True, choices=("issue", "pr"))
    parser.add_argument("--meta", required=True, help="JSON file with title, body, labels, assignees")
    parser.add_argument("--files", help="Optional JSON file with changed PR files")
    parser.add_argument("--event-action", default="opened", help="GitHub webhook event action")
    parser.add_argument("--json-out", help="Optional output path for JSON result")
    args = parser.parse_args(argv)

    meta = json.loads(Path(args.meta).read_text(encoding="utf-8"))
    changed_files: list[str] = []
    if args.files:
        raw_files = json.loads(Path(args.files).read_text(encoding="utf-8"))
        for entry in raw_files:
            if isinstance(entry, str):
                changed_files.append(entry)
            elif isinstance(entry, dict) and entry.get("filename"):
                changed_files.append(str(entry["filename"]))

    result = evaluate_auto_assign(
        kind=args.kind,
        title=str(meta.get("title") or ""),
        body=str(meta.get("body") or ""),
        labels=list(meta.get("labels") or []),
        changed_files=changed_files,
        existing_assignees=list(meta.get("assignees") or []),
        event_action=args.event_action,
    )

    payload = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
    if args.json_out:
        Path(args.json_out).write_text(payload, encoding="utf-8")
    else:
        sys.stdout.write(payload)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
