#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Host unit tests for scripts/hil_queue.py."""
from __future__ import annotations

import json
import socket
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import hil_queue as hq


class HilQueueTests(unittest.TestCase):
    def test_priority_fifo_enqueue_cancel_and_mock_run(self) -> None:
        with tempfile.TemporaryDirectory(prefix="opd-hilq-") as td:
            qdir = Path(td) / "queue"
            j_low = hq.enqueue_job(
                qdir,
                kind="dev_cycle",
                worktree=ROOT,
                tag="low-prio",
                suite="smoke",
                autoreset_sec=300,
                priority=80,
            )
            j_high = hq.enqueue_job(
                qdir,
                kind="hot_deploy",
                worktree=ROOT,
                tag="high-prio",
                app="OPDTouchControl",
                verify_only=True,
                priority=10,
            )
            j_cancel = hq.enqueue_job(
                qdir,
                kind="nightly",
                worktree=ROOT,
                tag="to-cancel",
                priority=90,
            )

            cancelled = hq.cancel_job(qdir, j_cancel["id"])
            self.assertEqual(cancelled["state"], "cancelled")

            dry = hq.run_next_job(qdir, dry_run=True)
            self.assertIsNotNone(dry)
            self.assertEqual(dry["id"], j_high["id"])
            self.assertIn("--verify-only", dry["stages"][0]["argv"])

            r1 = hq.run_next_job(qdir, mock_exec=True, no_lease=True)
            self.assertIsNotNone(r1)
            self.assertEqual(r1["id"], j_high["id"])
            self.assertEqual(r1["state"], "passed")
            self.assertTrue(Path(r1["report_md"]).is_file())

            dry2 = hq.run_next_job(qdir, dry_run=True)
            self.assertEqual(dry2["id"], j_low["id"])
            argv = dry2["stages"][0]["argv"]
            self.assertIn("--suite", argv)
            self.assertIn("smoke", argv)
            self.assertIn("--autoreset", argv)
            self.assertIn("300", argv)

            r2 = hq.run_next_job(qdir, mock_exec=True, no_lease=True)
            self.assertEqual(r2["state"], "passed")
            res_json = Path(r2["run_dir"]) / "result.json"
            self.assertEqual(json.loads(res_json.read_text(encoding="utf-8"))["job"]["state"], "passed")
            self.assertIsNone(hq.run_next_job(qdir, mock_exec=True))

    def test_custom_command_failure_and_timeout_preserves_stdout(self) -> None:
        with tempfile.TemporaryDirectory(prefix="opd-hilq-fail-") as td:
            qdir = Path(td) / "queue"
            hq.enqueue_job(
                qdir,
                kind="custom",
                worktree=ROOT,
                tag="fail-case",
                custom_cmd=[sys.executable, "-c", "import sys; sys.exit(7)"],
            )
            res = hq.run_next_job(qdir, mock_exec=False, no_lease=True)
            self.assertIsNotNone(res)
            self.assertEqual(res["state"], "failed")
            self.assertEqual(res["exit_code"], 7)

            # Timeout test: prints partial stdout, then hangs -> must kill process group and preserve stdout!
            hq.enqueue_job(
                qdir,
                kind="custom",
                worktree=ROOT,
                tag="timeout-case",
                timeout_sec=1,
                custom_cmd=[sys.executable, "-u", "-c", "import time; print('BEFORE_TIMEOUT', flush=True); time.sleep(30)"],
            )
            res_t = hq.run_next_job(qdir, mock_exec=False, no_lease=True)
            self.assertIsNotNone(res_t)
            self.assertEqual(res_t["state"], "failed")
            self.assertEqual(res_t["exit_code"], 124)
            out_txt = (Path(res_t["run_dir"]) / "custom.stdout.log").read_text(encoding="utf-8")
            self.assertIn("BEFORE_TIMEOUT", out_txt)

    def test_stale_running_job_reclaimed(self) -> None:
        with tempfile.TemporaryDirectory(prefix="opd-hilq-stale-") as td:
            qdir = Path(td) / "queue"
            job = hq.enqueue_job(qdir, kind="nightly", worktree=ROOT, tag="stale")
            jp = qdir / "jobs" / f"{job['id']}.json"
            data = json.loads(jp.read_text(encoding="utf-8"))
            data["state"] = "running"
            data["worker_pid"] = 99999999  # non-existent PID
            data["worker_host"] = socket.gethostname()
            jp.write_text(json.dumps(data), encoding="utf-8")

            reclaimed = hq.reclaim_stale_running_jobs(qdir, requeue=False)
            self.assertEqual(reclaimed, [job["id"]])
            updated = json.loads(jp.read_text(encoding="utf-8"))
            self.assertEqual(updated["state"], "failed")
            self.assertEqual(updated["exit_code"], 137)

    def test_validation_guards(self) -> None:
        with tempfile.TemporaryDirectory(prefix="opd-hilq-val-") as td:
            qdir = Path(td) / "queue"
            with self.assertRaises(ValueError):
                hq.enqueue_job(qdir, kind="dev_cycle", worktree=ROOT)
            with self.assertRaises(ValueError):
                hq.enqueue_job(qdir, kind="dev_cycle", worktree=ROOT, suite="smoke", probe="hwmon_m1")
            with self.assertRaises(ValueError):
                hq.enqueue_job(qdir, kind="hot_deploy", worktree=ROOT, app="OPDTouchControl")  # needs --bundle or --verify-only
            with self.assertRaises(ValueError):
                hq.enqueue_job(qdir, kind="dev_cycle", worktree=ROOT, suite="smoke", autoreset_sec=30)
            with self.assertRaises(ValueError):
                hq.enqueue_job(qdir, kind="dev_cycle", worktree=ROOT, suite="smoke", autoreset_sec=99999)


if __name__ == "__main__":
    unittest.main()
