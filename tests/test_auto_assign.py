#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Host unit tests for scripts/auto_assign.py and GitHub auto-assignment workflows."""
from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))

import auto_assign as aa  # noqa: E402


PR_TEMPLATE_BOILERPLATE = """
## 变更摘要与根因 / Summary & Root Cause

<!--
  涉及 GPU / 深度睡眠 / Apple ID 仅作模板示例
-->

- 关联 Issue：`Refs #12`
- 变更动机与根因：{summary}

## 变更范围 / Scope
- [x] 内核驱动 / 板级配置（`board/opd2515/`）
- [ ] 内核补丁（仅限 `board/opd2515/patches/xnu/`）

> **涉及 7 个独立 Fork 仓时必填**（`UniXNU`、`DarwinBoot`、`RamBlock`、`ArmSmmu4K`、`XnuPrelink`、`AdrenoMetal`、`gbl_root_canoe`）：
> 对应 Fork 仓的 PR 链接：`无`

## 专项质量门禁（命中对应类别时必填）

### A. 性能 / 发热 / 功耗 / 掉帧 / 掉线 / 稳定性 PR
- [x] 不适用

### C. 跨 ColorOS 固件版本 / 高通子系统 / `.pins` 相关 PR（Wi-Fi、蓝牙、GPU、VPU、ADSP、引导/槽位、构建校验）
- [x] 不适用

## 提交前强制检查 / Mandatory Checklist
- [x] **无专有/敏感文件或隐私信息**：未提交 Apple IPSW/KDK、vendor 固件
"""


ISSUE_FORM_WITH_SUMMARY = """
### 故障发生阶段
E. 已进桌面，单个功能异常（Wi-Fi/蓝牙/触控/键盘/笔/显示/快充等）

### Release 版本、构建指纹与机型规格
v0.5.2 · OPD2515

### 粘贴 SUMMARY.md 摘要（并将 .zip 脱敏诊断包拖入下方）
```text
gpu_dcvs=1 gpu_ifpc=1 ddr_auto=1 freq_gov=1 smmu_err=0
apple_id=ok airdrop=ready
```
gpu_dcvs=1 gpu_ifpc=1 ddr_auto=1 smmu_err=0

### 触发操作、复现频率与实际现象
{desc}

### 提交前确认
- [x] 我已确认设备为 OPPO Pad Mini (OPD2515)
"""


class AutoAssignIssueTests(unittest.TestCase):
    def test_issue_deep_sleep_wake_assigns_songyt1110(self) -> None:
        res = aa.evaluate_auto_assign(
            kind="issue",
            title="[Bug] 息屏进入深度睡眠后按电源键无法唤醒",
            body=ISSUE_FORM_WITH_SUMMARY.format(
                desc="合盖或按电源键进入深睡约 10 分钟后，再按电源键黑屏无响应。"
            ),
        )
        self.assertEqual(res["desired_assignees"], ["Songyt1110"])
        self.assertEqual(res["assignees_to_add"], ["Songyt1110"])

    def test_issue_cpu_gpu_scheduling_assigns_songyt1110(self) -> None:
        res = aa.evaluate_auto_assign(
            kind="issue",
            title="[Bug] 开启 GPU IFPC 与 DCVS 后高负载降频掉帧",
            body="CPU/GPU 性能调度在负载上升时大核频点拉不上去，开启 gpu_ifpc 后明显卡顿。",
        )
        self.assertEqual(res["desired_assignees"], ["Songyt1110"])

    def test_issue_gpu_core_driver_report_topic_assigns_songyt1110(self) -> None:
        body = (
            "<!-- opd2515-report: v1\ntopic: gpu\nhas_diag_bundle: true\n-->\n"
            "打开 Metal 渲染页面时 Adreno 829 出现 GPU fault。"
        )
        res = aa.evaluate_auto_assign(
            kind="issue",
            title="[Bug] 桌面动画偶发卡死",
            body=body,
        )
        self.assertEqual(res["desired_assignees"], ["Songyt1110"])
        self.assertTrue(
            any("report_topic:gpu" in r for m in res["matched_rules"] for r in m["reasons"])
        )

    def test_issue_apple_ecosystem_airdrop_assigns_guangyiding(self) -> None:
        res = aa.evaluate_auto_assign(
            kind="issue",
            title="[Bug] 隔空投送 AirDrop 搜不到附近 iPhone",
            body=ISSUE_FORM_WITH_SUMMARY.format(
                desc="打开 AirDrop 设为所有人后，iPhone 无法发现平板，AWDL 信道未对齐。"
            ),
        )
        self.assertEqual(res["desired_assignees"], ["GuangYiDing"])
        self.assertEqual(res["assignees_to_add"], ["GuangYiDing"])

    def test_issue_apple_id_icloud_handoff_assigns_guangyiding(self) -> None:
        res = aa.evaluate_auto_assign(
            kind="issue",
            title="[Bug] iCloud 与接力 Handoff 登录失败",
            body="登录 Apple ID 后 iCloud 云盘同步卡住，且通用剪贴板和随航不可用。",
        )
        self.assertEqual(res["desired_assignees"], ["GuangYiDing"])

    def test_issue_both_domains_assigns_both_developers(self) -> None:
        res = aa.evaluate_auto_assign(
            kind="issue",
            title="[Bug] 深度睡眠唤醒后 AirDrop 失效且 GPU 掉帧",
            body="从深睡唤醒后 AWDL 隔空投送不可用，同时 Adreno GPU 频率锁在最低档。",
        )
        self.assertEqual(res["desired_assignees"], ["Songyt1110", "GuangYiDing"])

    def test_issue_unrelated_with_summary_telemetry_does_not_false_positive(self) -> None:
        res = aa.evaluate_auto_assign(
            kind="issue",
            title="[Bug] 外接 USB-C 耳机音量按键步进太大",
            body=ISSUE_FORM_WITH_SUMMARY.format(
                desc="插入 Type-C 数字耳机后，按一次音量加键声音变化太大，希望细化曲线。"
            ),
        )
        self.assertEqual(res["desired_assignees"], [])
        self.assertFalse(res["should_assign"])


class AutoAssignPrTests(unittest.TestCase):
    def test_pr_gpu_driver_files_assign_songyt1110(self) -> None:
        res = aa.evaluate_auto_assign(
            kind="pr",
            title="fix(gpu): do not count interrupt resumes as TrustZone call failures",
            body=PR_TEMPLATE_BOILERPLATE.format(summary="修复 Adreno 829 AGX 驱动中断恢复计数。"),
            changed_files=[
                "board/opd2515/package/Opd2515AgxAccelerator.cpp",
                "board/opd2515/package/Opd2515Gen8Regs.h",
            ],
        )
        self.assertEqual(res["desired_assignees"], ["Songyt1110"])

    def test_pr_deep_sleep_lpm_files_assign_songyt1110(self) -> None:
        res = aa.evaluate_auto_assign(
            kind="pr",
            title="feat(pm): system sleep (off by default)",
            body=PR_TEMPLATE_BOILERPLATE.format(summary="新增 LPM 系统深度睡眠与电源键唤醒路径。"),
            changed_files=[
                "board/opd2515/package/Opd2515Lpm.cpp",
                "tests/lpm_host_test.cpp",
            ],
        )
        self.assertEqual(res["desired_assignees"], ["Songyt1110"])

    def test_pr_cpu_scheduler_patch_assigns_songyt1110(self) -> None:
        res = aa.evaluate_auto_assign(
            kind="pr",
            title="perf(sched): tune Oryon cluster placement",
            body=PR_TEMPLATE_BOILERPLATE.format(summary="优化大小核调度策略。"),
            changed_files=[
                "board/opd2515/patches/xnu/0033-opd2515-arm64-amp-edge-scheduler.patch",
            ],
        )
        self.assertEqual(res["desired_assignees"], ["Songyt1110"])

    def test_pr_awdl_and_keystore_files_assign_guangyiding(self) -> None:
        res = aa.evaluate_auto_assign(
            kind="pr",
            title="fix(awdl): stabilize peer discovery channel sequence",
            body=PR_TEMPLATE_BOILERPLATE.format(summary="修复 AirDrop AWDL 发现稳定性。"),
            changed_files=[
                "board/opd2515/package/Opd2515WifiAwdl.cpp",
                "tests/awdl_host_test.cpp",
            ],
        )
        self.assertEqual(res["desired_assignees"], ["GuangYiDing"])

        res_aks = aa.evaluate_auto_assign(
            kind="pr",
            title="fix(opd2515): support read-only AKS selector 31 configuration",
            body=PR_TEMPLATE_BOILERPLATE.format(summary="补齐 KeyStore 只读配置。"),
            changed_files=[
                "board/opd2515/package/Opd2515KeyStoreConfig.h",
                "tests/keystore_config_host_test.cpp",
            ],
        )
        self.assertEqual(res_aks["desired_assignees"], ["GuangYiDing"])

    def test_pr_boilerplate_does_not_false_positive_for_unrelated_pr(self) -> None:
        res = aa.evaluate_auto_assign(
            kind="pr",
            title="fix(bt): try fallback rampatch container on controller rejection",
            body=PR_TEMPLATE_BOILERPLATE.format(summary="修复蓝牙固件双容器回退逻辑。"),
            changed_files=[
                "board/opd2515/package/Opd2515Bluetooth.c",
                "tests/bt_host_test.cpp",
            ],
        )
        self.assertEqual(res["desired_assignees"], [])
        self.assertFalse(res["should_assign"])

    def test_noisy_body_mentions_do_not_cross_trigger_unrelated_domain(self) -> None:
        # Generic "handoff" in unlock PR title should not match Apple Continuity Handoff
        res_unlock = aa.evaluate_auto_assign(
            kind="pr",
            title="feat(unlock): offer native Aqua locking and accelerate UURemote handoff",
            body=PR_TEMPLATE_BOILERPLATE.format(summary="加速 UURemote handoff 会话交接。"),
            changed_files=["tools/tablet/OPDUnlock/main.swift"],
        )
        self.assertEqual(res_unlock["desired_assignees"], [])

        # Casual Siri mention in an AGX GPU memory issue body should only assign Songyt1110
        res_agx = aa.evaluate_auto_assign(
            kind="issue",
            title="[Bug] 每个 AGXDeviceUserClient 预占过多 GPU 内存",
            body="即使未提交渲染任务，Siri 等系统进程创建 AGX 上下文也会预占 200MB 内存。",
        )
        self.assertEqual(res_agx["desired_assignees"], ["Songyt1110"])

        # Casual AirPods comparison in an audio EQ PR body should not match Apple ecosystem
        res_audio = aa.evaluate_auto_assign(
            kind="pr",
            title="feat(audio): add ACDB speaker calibration extractor",
            body=PR_TEMPLATE_BOILERPLATE.format(summary="对比 AirPods 频响曲线调校扬声器 EQ。"),
            changed_files=["board/opd2515/package/Opd2515AudioDevice.cpp"],
        )
        self.assertEqual(res_audio["desired_assignees"], [])

        # Explicit AirPods/Siri in title SHOULD match Apple ecosystem
        res_airpods = aa.evaluate_auto_assign(
            kind="issue",
            title="[Bug] AirPods 自动切换与空间音频异常",
            body="连接 AirPods Pro 后无法正常协同切换。",
        )
        self.assertEqual(res_airpods["desired_assignees"], ["GuangYiDing"])

    def test_manual_reassignment_respected_on_edited_and_synchronize(self) -> None:
        # On edited/synchronize, if an assignee is already present, do not re-add
        res_edit = aa.evaluate_auto_assign(
            kind="pr",
            title="fix(gpu): fix GMU timeout handling",
            body="修复 GMU 超时",
            changed_files=["board/opd2515/package/Opd2515GpuProbe.cpp"],
            existing_assignees=["GuangYiDing"],
            event_action="edited",
        )
        self.assertEqual(res_edit["desired_assignees"], ["Songyt1110"])
        self.assertEqual(res_edit["assignees_to_add"], [])
        self.assertFalse(res_edit["should_assign"])

        # On edited when currently unassigned, auto-assign fills in
        res_empty = aa.evaluate_auto_assign(
            kind="issue",
            title="[Bug] 休眠后无法唤醒",
            body="深睡唤醒黑屏",
            existing_assignees=[],
            event_action="edited",
        )
        self.assertEqual(res_empty["assignees_to_add"], ["Songyt1110"])
        self.assertTrue(res_empty["should_assign"])

    def test_cli_json_roundtrip(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            meta_path = Path(td) / "meta.json"
            files_path = Path(td) / "files.json"
            out_path = Path(td) / "out.json"
            meta_path.write_text(
                json.dumps(
                    {
                        "title": "feat(airdrop): improve AWDL handoff",
                        "body": "改善苹果生态隔空投送体验",
                        "labels": [],
                        "assignees": [],
                    }
                ),
                encoding="utf-8",
            )
            files_path.write_text(
                json.dumps([{"filename": "board/opd2515/package/Opd2515WifiAwdl.cpp"}]),
                encoding="utf-8",
            )
            subprocess.run(
                [
                    sys.executable,
                    str(ROOT / "scripts/auto_assign.py"),
                    "--kind",
                    "pr",
                    "--meta",
                    str(meta_path),
                    "--files",
                    str(files_path),
                    "--event-action",
                    "opened",
                    "--json-out",
                    str(out_path),
                ],
                check=True,
            )
            data = json.loads(out_path.read_text(encoding="utf-8"))
            self.assertEqual(data["assignees_to_add"], ["GuangYiDing"])


class WorkflowWiringTests(unittest.TestCase):
    def test_workflows_wire_auto_assign_safely(self) -> None:
        issue_wf = (ROOT / ".github/workflows/issue-triage.yml").read_text(encoding="utf-8")
        pr_wf = (ROOT / ".github/workflows/pr-policy.yml").read_text(encoding="utf-8")
        codeowners = (ROOT / ".github/CODEOWNERS").read_text(encoding="utf-8")

        self.assertIn("scripts/auto_assign.py", issue_wf)
        self.assertIn("addAssignees", issue_wf)
        self.assertIn("scripts/auto_assign.py", pr_wf)
        self.assertIn("addAssignees", pr_wf)
        self.assertIn("@Songyt1110", codeowners)
        self.assertIn("@GuangYiDing", codeowners)

        # Ensure neither workflow interpolates untrusted title/body into shell
        for wf in (issue_wf, pr_wf):
            self.assertNotIn("github.event.issue.title", wf)
            self.assertNotIn("github.event.issue.body", wf)
            self.assertNotIn("github.event.pull_request.title", wf)
            self.assertNotIn("github.event.pull_request.body", wf)


if __name__ == "__main__":
    unittest.main()
