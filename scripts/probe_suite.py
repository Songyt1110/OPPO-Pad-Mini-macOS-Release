#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Composite Serial Probe Suite Compiler & Per-Probe Result Summarizer.

Compiles a declarative `.suite` file (under `scripts/probes/suites/`) or a
comma-separated list of `.steps` probe names into a single boot-ready `.steps`
file so multiple non-conflicting probes execute sequentially in ONE tablet boot.

Key guarantees:
  - Supports both block (`@on-fail` / `@always` / `@main`) and single-line inline
    (`@on-fail <step>` / `@always <step>`) directives.
  - Preserves every probe's `@fail-regex`, `@summary-regex`, `@on-fail`, and
    `@always` directives (deduplicated while keeping declaration order) and stores
    `fail_regexes` in the `.manifest.json` so log summarization catches real
    serial panics/SMMU faults directly in raw serial logs.
  - Wraps each probe with unique `bench begin suite_p<N>_<name>` / `bench end`
    serial boundary markers so per-probe PASS/FAIL assertions are strictly isolated
    to each probe's own log window (preventing cross-probe false positives).
  - Deduplicates redundant generic boot-readiness `wait:` steps across probes 2..N.
  - Zero third-party Python dependencies.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PROBES_DIR = ROOT / "scripts/probes"
SUITES_DIR = PROBES_DIR / "suites"

# Match generic boot-readiness wait steps in raw `.steps` source lines (where `[` is escaped as `\[`).
_COMMON_BOOT_WAIT_RE = re.compile(
    r"^wait\??:(?:agx: started|\\\[hwmon\\\] ready:|\\\[s6\\\]|\\\[wifi\\\] \\\(ready|loginwindow|OPD2515-VIDEO)"
)


@dataclass
class SuiteSpec:
    name: str
    description: str = ""
    post_decode: str = "auto"
    probes: list[str] = field(default_factory=list)


@dataclass
class ParsedSteps:
    name: str
    path: Path
    fail_regexes: list[str] = field(default_factory=list)
    summary_regexes: list[str] = field(default_factory=list)
    main_steps: list[str] = field(default_factory=list)
    on_fail_steps: list[str] = field(default_factory=list)
    always_steps: list[str] = field(default_factory=list)


def list_suites(suites_dir: Path = SUITES_DIR) -> list[SuiteSpec]:
    out: list[SuiteSpec] = []
    if not suites_dir.is_dir():
        return out
    for p in sorted(suites_dir.glob("*.suite")):
        out.append(parse_suite_file(p))
    return out


def parse_suite_file(path: Path) -> SuiteSpec:
    spec = SuiteSpec(name=path.stem)
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("@description "):
            spec.description = line[len("@description "):].strip()
        elif line.startswith("@post-decode "):
            spec.post_decode = line[len("@post-decode "):].strip()
        elif line.startswith("@"):
            raise ValueError(f"Unknown suite directive in {path}: {line}")
        else:
            spec.probes.append(line)
    if not spec.probes:
        raise ValueError(f"Suite {path} contains no probes")
    return spec


def resolve_probe_path(probe_name: str, probes_dir: Path = PROBES_DIR) -> Path:
    cand = Path(probe_name)
    if cand.is_file():
        return cand
    stem = probe_name[:-6] if probe_name.endswith(".steps") else probe_name
    for p in (probes_dir / f"{stem}.steps", probes_dir / probe_name):
        if p.is_file():
            return p
    raise FileNotFoundError(
        f"Probe '{probe_name}' not found (checked path and {probes_dir}/{stem}.steps)"
    )


def resolve_suite_spec(
    suite_arg: str,
    *,
    suites_dir: Path = SUITES_DIR,
    probes_dir: Path = PROBES_DIR,
) -> SuiteSpec:
    if "," in suite_arg:
        probes = [p.strip() for p in suite_arg.split(",") if p.strip()]
        if not probes:
            raise ValueError("Empty inline probe list")
        for p in probes:
            resolve_probe_path(p, probes_dir)
        return SuiteSpec(
            name="custom",
            description=f"Inline composite suite ({len(probes)} probes)",
            post_decode="auto",
            probes=probes,
        )

    cand = Path(suite_arg)
    if cand.is_file():
        spec = parse_suite_file(cand)
    else:
        for p in (suites_dir / f"{suite_arg}.suite", suites_dir / suite_arg):
            if p.is_file():
                spec = parse_suite_file(p)
                break
        else:
            raise FileNotFoundError(
                f"Suite '{suite_arg}' not found (checked path and {suites_dir}/{suite_arg}.suite)"
            )
    for p in spec.probes:
        resolve_probe_path(p, probes_dir)
    return spec


def parse_steps_file(name: str, path: Path) -> ParsedSteps:
    ps = ParsedSteps(name=name, path=path)
    section = "main"
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("@fail-regex "):
            ps.fail_regexes.append(line[len("@fail-regex "):].strip())
        elif line.startswith("@summary-regex "):
            ps.summary_regexes.append(line[len("@summary-regex "):].strip())
        elif line == "@on-fail":
            section = "on_fail"
        elif line.startswith("@on-fail "):
            step = line[len("@on-fail "):].strip()
            if step:
                ps.on_fail_steps.append(step)
        elif line == "@always":
            section = "always"
        elif line.startswith("@always "):
            step = line[len("@always "):].strip()
            if step:
                ps.always_steps.append(step)
        elif line == "@main":
            section = "main"
        elif section == "main":
            ps.main_steps.append(line)
        elif section == "on_fail":
            ps.on_fail_steps.append(line)
        elif section == "always":
            ps.always_steps.append(line)
    return ps


def _dedup_preserve(items: list[str]) -> list[str]:
    seen: set[str] = set()
    out: list[str] = []
    for item in items:
        if item not in seen:
            seen.add(item)
            out.append(item)
    return out


def _safe_marker_tag(idx: int, name: str) -> str:
    slug = re.sub(r"[^A-Za-z0-9_]+", "_", name).strip("_")[:24]
    return f"suite_p{idx}_{slug}"


def compile_suite(
    suite_arg: str,
    out_steps: Path,
    *,
    disarm_autoreset: bool = False,
    suites_dir: Path = SUITES_DIR,
    probes_dir: Path = PROBES_DIR,
) -> dict:
    spec = resolve_suite_spec(suite_arg, suites_dir=suites_dir, probes_dir=probes_dir)
    parsed_list = [
        parse_steps_file(p, resolve_probe_path(p, probes_dir))
        for p in spec.probes
    ]

    fail_rxs = _dedup_preserve([rx for ps in parsed_list for rx in ps.fail_regexes])
    sum_rxs = _dedup_preserve([rx for ps in parsed_list for rx in ps.summary_regexes])
    on_fail = _dedup_preserve([st for ps in parsed_list for st in ps.on_fail_steps])
    always = _dedup_preserve([st for ps in parsed_list for st in ps.always_steps])

    lines: list[str] = [
        f"# Auto-generated composite probe suite: {spec.name}",
        f"# Probes ({len(parsed_list)}): {', '.join(spec.probes)}",
    ]
    for rx in fail_rxs:
        lines.append(f"@fail-regex {rx}")
    if sum_rxs:
        lines.append(f"@summary-regex {'|'.join(sum_rxs)}")
    lines.append("")

    manifest_probes: list[dict] = []
    boot_wait_seen = False

    for idx, ps in enumerate(parsed_list):
        tag = _safe_marker_tag(idx + 1, ps.name)
        lines.append(f"# === SUITE PROBE {idx + 1}/{len(parsed_list)}: {ps.name} ===")
        emitted_steps: list[str] = []
        leading_waits: list[str] = []
        body_steps: list[str] = []
        skipped_leading_sleep = False

        for step in ps.main_steps:
            if idx == 0 and not body_steps and step.startswith(("wait:", "wait?:")):
                leading_waits.append(step)
                boot_wait_seen = True
                continue
            if idx > 0 and boot_wait_seen and not body_steps and not leading_waits:
                if _COMMON_BOOT_WAIT_RE.match(step):
                    continue
                if not skipped_leading_sleep and step.startswith("sleep:"):
                    skipped_leading_sleep = True
                    continue
            if _COMMON_BOOT_WAIT_RE.match(step):
                boot_wait_seen = True
                if idx == 0 and not body_steps:
                    leading_waits.append(step)
                    continue
            body_steps.append(step)

        # Probe 1's boot-readiness waits run before its `bench begin` marker so the kernel
        # serial command worker is ready to echo `[bench] BEGIN ...`.
        lines.extend(leading_waits)
        lines.append(f"exec?:bench begin {tag}::\\[bench\\] BEGIN {tag}::5")
        lines.extend(body_steps)
        lines.append(f"exec?:bench end {tag}::\\[bench\\] END {tag}::5")
        emitted_steps = leading_waits + body_steps

        if idx < len(parsed_list) - 1:
            lines.append("exec:sys snap::\\[sys\\] snap:.*smmu_err=0::10")
        lines.append("")

        manifest_probes.append({
            "index": idx + 1,
            "name": ps.name,
            "marker": tag,
            "source": str(ps.path),
            "step_count": len(emitted_steps),
            "steps": emitted_steps,
        })

    if disarm_autoreset:
        always = _dedup_preserve(
            ["exec?:bootguard autoreset off::\\[boot-guard\\]::5"] + always
        )

    if on_fail:
        lines.append("@on-fail")
        lines.extend(on_fail)
        lines.append("")

    if always:
        lines.append("@always")
        lines.extend(always)
        lines.append("")

    out_steps.parent.mkdir(parents=True, exist_ok=True)
    out_steps.write_text("\n".join(lines).rstrip() + "\n", encoding="utf-8")

    manifest = {
        "suite": spec.name,
        "description": spec.description,
        "post_decode": spec.post_decode,
        "compiled_steps": str(out_steps),
        "probe_count": len(manifest_probes),
        "fail_regex_count": len(fail_rxs),
        "fail_regexes": fail_rxs,
        "probes": manifest_probes,
    }
    manifest_path = out_steps.with_suffix(".manifest.json")
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    manifest["manifest_path"] = str(manifest_path)
    return manifest


def _extract_step_regex(step: str) -> str | None:
    if step.startswith("exec:") or step.startswith("exec?:"):
        body = step.split(":", 1)[1]
        parts = body.split("::")
        if len(parts) >= 2 and parts[1]:
            return parts[1]
        return None
    if step.startswith(("wait:", "wait?:", "assert:")):
        body = step.split(":", 1)[1]
        parts = body.split("::")
        if parts and parts[0]:
            return parts[0]
    return None


def _slice_probe_window(text: str, marker: str | None) -> tuple[str, str, bool, bool]:
    """Slice serial output for one probe using `[bench] BEGIN/END <marker>`.

    Returns (window, prefix_to_end, reached, isolated):
      - `window`: output strictly between BEGIN and END of this probe (used for `exec:`/`assert:`).
      - `prefix_to_end`: output from boot start up to END of this probe (used for one-shot boot `wait:`,
        faithful to `usb_console.py` start_off=0 without leaking future probes).
      - `reached`: False if this probe's BEGIN marker is absent when other suite markers exist.
      - `isolated`: True when suite boundary markers were used.
    """
    if not marker:
        return text, text, True, False
    m_begin = re.search(rf"\[bench\] BEGIN {re.escape(marker)}\b", text)
    if not m_begin:
        if "[bench] BEGIN suite_p" in text:
            return "", "", False, True
        return text, text, True, False
    start = m_begin.end()
    m_end = re.search(rf"\[bench\] END {re.escape(marker)}\b", text[start:])
    end = start + m_end.start() if m_end else len(text)
    return text[start:end], text[:end], True, True


def summarize_suite_log(manifest_path: Path, log_path: Path, out_md: Path | None = None, out_json: Path | None = None) -> dict:
    """Evaluate per-probe PASS/FAIL from a composite suite serial capture."""
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    text = log_path.read_text(encoding="utf-8", errors="replace") if log_path.is_file() else ""

    matched_fail_rxs: list[str] = []
    if re.search(r"FAIL-REGEX TRIGGERED|Probe Status:\s*FAIL", text, re.MULTILINE):
        matched_fail_rxs.append("session-fail-marker")
    for frx in manifest.get("fail_regexes", []):
        try:
            if re.search(frx, text, re.MULTILINE):
                matched_fail_rxs.append(frx)
        except re.error:
            continue
    fail_triggered = len(matched_fail_rxs) > 0

    probe_results: list[dict] = []
    passed = 0
    failed = 0

    for probe in manifest.get("probes", []):
        marker = probe.get("marker")
        window, prefix_to_end, reached, isolated = _slice_probe_window(text, marker)
        required_rxs: list[str] = []
        matched_rxs: list[str] = []
        missing_rxs: list[str] = []
        for st in probe.get("steps", []):
            if st.startswith(("wait?:", "exec?:", "send:", "sleep:")):
                continue
            rx = _extract_step_regex(st)
            if not rx:
                continue
            required_rxs.append(rx)
            if not reached:
                missing_rxs.append(rx)
                continue
            # One-shot boot `wait:` checks boot-to-probe-end prefix (matching usb_console.py start_off=0);
            # `exec:` and `assert:` strictly check this probe's isolated window.
            haystack = prefix_to_end if st.startswith("wait:") else window
            try:
                if re.search(rx, haystack, re.MULTILINE):
                    matched_rxs.append(rx)
                else:
                    missing_rxs.append(rx)
            except re.error:
                missing_rxs.append(rx)

        ok = reached and (len(missing_rxs) == 0) and (not fail_triggered) and (len(text) > 0)
        if ok:
            passed += 1
        else:
            failed += 1
        probe_results.append({
            "name": probe["name"],
            "marker": marker,
            "isolated": isolated,
            "status": "PASS" if ok else "FAIL",
            "matched": len(matched_rxs),
            "required": len(required_rxs),
            "missing": missing_rxs[:5],
        })

    overall = "PASS" if (failed == 0 and not fail_triggered and len(probe_results) > 0) else "FAIL"
    report = {
        "suite": manifest.get("suite", "unknown"),
        "overall": overall,
        "passed": passed,
        "failed": failed,
        "total": len(probe_results),
        "fail_regex_or_session_failed": fail_triggered,
        "matched_fail_regexes": matched_fail_rxs[:10],
        "log": str(log_path),
        "probes": probe_results,
    }

    if out_json:
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    if out_md:
        md = [
            f"# Composite Probe Suite Report: `{report['suite']}`",
            "",
            f"- Overall: **{overall}** ({passed}/{len(probe_results)} probes passed)",
            f"- Log: `{log_path.name}`",
            f"- Session/Fail-Regex Triggered: `{fail_triggered}`",
        ]
        if matched_fail_rxs:
            md.append(f"- Matched Fail Regexes: {', '.join(f'`{r}`' for r in matched_fail_rxs[:5])}")
        md.extend([
            "",
            "| # | Probe | Status | Isolated | Required Assertions | Missing (first 3) |",
            "|---|---|---|---|---|---|",
        ])
        for idx, pr in enumerate(probe_results, 1):
            miss = ", ".join(f"`{m}`" for m in pr["missing"][:3]) if pr["missing"] else "-"
            md.append(
                f"| {idx} | `{pr['name']}` | **{pr['status']}** | `{pr['isolated']}` | {pr['matched']}/{pr['required']} | {miss} |"
            )
        out_md.parent.mkdir(parents=True, exist_ok=True)
        out_md.write_text("\n".join(md) + "\n", encoding="utf-8")

    return report


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)

    sp_ls = sub.add_parser("list", help="List available composite probe suites")
    sp_ls.add_argument("--json", action="store_true")

    sp_cmp = sub.add_parser("compile", help="Compile a suite or comma-separated probes into one .steps file")
    sp_cmp.add_argument("suite", help="Suite name (e.g. smoke, net, power, full), .suite path, or comma-separated probe list")
    sp_cmp.add_argument("--out", type=Path, required=True, help="Output composite .steps path")
    sp_cmp.add_argument("--disarm-autoreset", action="store_true", help="Prepend 'bootguard autoreset off' to @always")
    sp_cmp.add_argument("--json", action="store_true")

    sp_sum = sub.add_parser("summarize", help="Summarize per-probe PASS/FAIL from a captured serial log")
    sp_sum.add_argument("--manifest", type=Path, required=True)
    sp_sum.add_argument("--log", type=Path, required=True)
    sp_sum.add_argument("--out-md", type=Path, default=None)
    sp_sum.add_argument("--out-json", type=Path, default=None)
    sp_sum.add_argument("--json", action="store_true")

    args = ap.parse_args()
    if args.cmd == "list":
        suites = list_suites()
        if args.json:
            print(json.dumps([
                {
                    "name": s.name,
                    "description": s.description,
                    "post_decode": s.post_decode,
                    "probes": s.probes,
                }
                for s in suites
            ], indent=2))
        else:
            for s in suites:
                print(f"{s.name:14s} [{s.post_decode:7s}] ({len(s.probes):2d} probes)  {s.description}")
                print(f"               probes: {', '.join(s.probes)}")
        return 0

    if args.cmd == "compile":
        manifest = compile_suite(args.suite, args.out, disarm_autoreset=args.disarm_autoreset)
        if args.json:
            print(json.dumps(manifest, indent=2))
        else:
            print(
                f"Compiled suite '{manifest['suite']}' ({manifest['probe_count']} probes, "
                f"post_decode={manifest['post_decode']}) -> {manifest['compiled_steps']}"
            )
        return 0

    if args.cmd == "summarize":
        rep = summarize_suite_log(args.manifest, args.log, out_md=args.out_md, out_json=args.out_json)
        if args.json:
            print(json.dumps(rep, indent=2))
        else:
            print(f"Suite '{rep['suite']}': {rep['overall']} ({rep['passed']}/{rep['total']} passed)")
        return 0 if rep["overall"] == "PASS" else 4

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
