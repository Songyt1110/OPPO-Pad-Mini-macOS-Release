#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Unattended Hardware-in-the-Loop (HIL) Job Queue for OPPO Pad Mini (OPD2515).

Turns a single physical OPD2515 tablet into a shared, unattended FIFO test runner
across multiple Git worktrees and parallel AI/developer branches.

Key robustness features:
  - Atomic file-backed FIFO queue (`flock`-serialized) under `out/hil-queue/` (or `--queue-dir`).
  - Tracks `worker_pid` + `worker_host` on `running` jobs and automatically reclaims
    orphaned `running` jobs if a worker dies unexpectedly (SIGKILL / crash).
  - Runs each stage in its own process group (`start_new_session=True`) and terminates
    the entire process group (`os.killpg`) on timeout or Ctrl+C so `device_lease.py`
    never leaks an orphaned tablet child.
  - Preserves captured stdout/stderr even on `TimeoutExpired` (decoding bytes safely).
  - Supports 4 job kinds (`dev_cycle`, `hot_deploy`, `nightly`, `custom`), `--dry-run`,
    and `--mock-exec`. Zero third-party Python dependencies.
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
import datetime
import fcntl
import json
import os
import shlex
import signal
import socket
import subprocess
import sys
import time
import uuid
from pathlib import Path
from typing import Iterator

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_QUEUE_DIR = ROOT / "out/hil-queue"
VALID_KINDS = ("dev_cycle", "hot_deploy", "nightly", "custom")
VALID_STATES = ("queued", "running", "passed", "failed", "cancelled")


def _utc_now() -> str:
    return datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def _pid_alive(pid: int) -> bool:
    if pid <= 0:
        return False
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    except OSError:
        return False


def _queue_paths(queue_dir: Path) -> tuple[Path, Path, Path]:
    jobs_dir = queue_dir / "jobs"
    runs_dir = queue_dir / "runs"
    lock_file = queue_dir / ".queue.lock"
    jobs_dir.mkdir(parents=True, exist_ok=True)
    runs_dir.mkdir(parents=True, exist_ok=True)
    return jobs_dir, runs_dir, lock_file


@contextmanager
def _queue_lock(queue_dir: Path) -> Iterator[None]:
    _, _, lock_file = _queue_paths(queue_dir)
    fd = os.open(str(lock_file), os.O_CREAT | os.O_RDWR, 0o644)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        yield
    finally:
        try:
            fcntl.flock(fd, fcntl.LOCK_UN)
        finally:
            os.close(fd)


def _atomic_write_json(path: Path, data: dict) -> None:
    tmp = path.with_suffix(path.suffix + f".tmp.{os.getpid()}")
    tmp.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    os.replace(tmp, path)


def _load_job(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def _list_jobs_unlocked(queue_dir: Path) -> list[dict]:
    jobs_dir, _, _ = _queue_paths(queue_dir)
    jobs: list[dict] = []
    for p in sorted(jobs_dir.glob("*.json")):
        try:
            jobs.append(_load_job(p))
        except Exception:
            continue
    jobs.sort(key=lambda j: (int(j.get("priority", 50)), str(j.get("created_at", "")), str(j.get("id", ""))))
    return jobs


def reclaim_stale_running_jobs(queue_dir: Path, *, requeue: bool = False) -> list[str]:
    """Detect `running` jobs whose worker PID on this host is dead and mark failed (or requeue)."""
    reclaimed: list[str] = []
    this_host = socket.gethostname()
    with _queue_lock(queue_dir):
        jobs_dir, _, _ = _queue_paths(queue_dir)
        for job in _list_jobs_unlocked(queue_dir):
            if job.get("state") != "running":
                continue
            wpid = int(job.get("worker_pid") or 0)
            whost = str(job.get("worker_host") or this_host)
            if whost == this_host and not _pid_alive(wpid):
                if requeue:
                    job["state"] = "queued"
                    job["worker_pid"] = None
                    job["worker_host"] = None
                    job["error"] = f"requeued after worker pid={wpid} died"
                else:
                    job["state"] = "failed"
                    job["exit_code"] = 137
                    job["finished_at"] = _utc_now()
                    job["error"] = f"orphaned running job reclaimed (worker pid={wpid} dead)"
                _atomic_write_json(jobs_dir / f"{job['id']}.json", job)
                reclaimed.append(job["id"])
    return reclaimed


def enqueue_job(
    queue_dir: Path,
    *,
    kind: str,
    worktree: Path,
    tag: str = "",
    suite: str = "",
    probe: str = "",
    autoreset_sec: int = 0,
    app: str = "",
    bundle: str = "",
    verify_only: bool = False,
    ui_cmd: str = "",
    custom_cmd: list[str] | None = None,
    priority: int = 50,
    timeout_sec: int = 1800,
    extra_args: list[str] | None = None,
) -> dict:
    if kind not in VALID_KINDS:
        raise ValueError(f"Unsupported job kind '{kind}' (expected one of {VALID_KINDS})")
    if kind == "dev_cycle":
        if suite and probe:
            raise ValueError("dev_cycle job cannot specify both --suite and --probe")
        if not suite and not probe:
            raise ValueError("dev_cycle job requires --suite or --probe")
    if kind == "hot_deploy":
        if not app:
            raise ValueError("hot_deploy job requires --app")
        if not bundle and not verify_only:
            raise ValueError("hot_deploy job requires --bundle <path> or --verify-only")
    if kind == "custom" and not custom_cmd:
        raise ValueError("custom job requires a command after --")
    if autoreset_sec != 0 and (autoreset_sec < 60 or autoreset_sec > 14400):
        raise ValueError("--autoreset must be 0 (off) or between 60 and 14400 seconds")

    wt = worktree.resolve()
    if not wt.is_dir():
        raise FileNotFoundError(f"Worktree directory not found: {wt}")

    ts = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    short_id = uuid.uuid4().hex[:6]
    safe_tag = "".join(ch if ch.isalnum() or ch in "._-" else "-" for ch in (tag or kind)).strip("-")[:32]
    job_id = f"{ts}-{safe_tag or kind}-{short_id}"

    job = {
        "id": job_id,
        "kind": kind,
        "state": "queued",
        "priority": int(priority),
        "tag": tag or safe_tag or kind,
        "worktree": str(wt),
        "suite": suite,
        "probe": probe,
        "autoreset_sec": int(autoreset_sec),
        "app": app,
        "bundle": bundle,
        "verify_only": bool(verify_only),
        "ui_cmd": ui_cmd,
        "custom_cmd": list(custom_cmd or []),
        "extra_args": list(extra_args or []),
        "timeout_sec": int(timeout_sec),
        "created_at": _utc_now(),
        "started_at": None,
        "finished_at": None,
        "worker_pid": None,
        "worker_host": None,
        "exit_code": None,
        "run_dir": None,
        "report_md": None,
        "error": None,
    }
    with _queue_lock(queue_dir):
        jobs_dir, _, _ = _queue_paths(queue_dir)
        _atomic_write_json(jobs_dir / f"{job_id}.json", job)
    return job


def cancel_job(queue_dir: Path, job_id: str) -> dict:
    with _queue_lock(queue_dir):
        jobs_dir, _, _ = _queue_paths(queue_dir)
        jp = jobs_dir / f"{job_id}.json"
        if not jp.is_file():
            raise FileNotFoundError(f"Job not found: {job_id}")
        job = _load_job(jp)
        if job["state"] != "queued":
            raise RuntimeError(f"Cannot cancel job {job_id} in state '{job['state']}'")
        job["state"] = "cancelled"
        job["finished_at"] = _utc_now()
        _atomic_write_json(jp, job)
        return job


def build_job_commands(job: dict, run_dir: Path) -> list[tuple[str, list[str], str]]:
    """Build deterministic (stage_name, argv, lease_mode) tuples for a job."""
    wt = Path(job["worktree"])
    kind = job["kind"]
    cmds: list[tuple[str, list[str], str]] = []

    if kind == "dev_cycle":
        log_path = run_dir / "boot.log"
        summary_path = run_dir / "boot-summary.md"
        argv = ["bash", str(wt / "scripts/dev_cycle.sh"), "--log", str(log_path), "--summary-out", str(summary_path)]
        if job.get("suite"):
            argv.extend(["--suite", str(job["suite"])])
        elif job.get("probe"):
            argv.extend(["--probe", str(job["probe"])])
        if int(job.get("autoreset_sec") or 0) > 0:
            argv.extend(["--autoreset", str(int(job["autoreset_sec"]))])
        argv.extend(["--lease-owner", f"hil_queue:{job['id']}"])
        argv.extend(job.get("extra_args") or [])
        cmds.append(("dev_cycle", argv, "none"))
        if job.get("ui_cmd"):
            cmds.append(("post_ui", shlex.split(str(job["ui_cmd"])), "exclusive-ui"))
    elif kind == "hot_deploy":
        argv = [
            sys.executable,
            str(wt / "scripts/hot_deploy.py"),
            str(job["app"]),
            "--report-dir",
            str(run_dir / "hot-deploy"),
        ]
        if job.get("verify_only"):
            argv.append("--verify-only")
        elif job.get("bundle"):
            argv.extend(["--bundle", str(job["bundle"])])
        argv.extend(job.get("extra_args") or [])
        cmds.append(("hot_deploy", argv, "exclusive-ui"))
        if job.get("ui_cmd"):
            cmds.append(("post_ui", shlex.split(str(job["ui_cmd"])), "exclusive-ui"))
    elif kind == "nightly":
        argv = [
            sys.executable,
            str(wt / "scripts/nightly_thermal_battery.py"),
            "--out-dir",
            str(run_dir / "nightly"),
        ]
        argv.extend(job.get("extra_args") or [])
        cmds.append(("nightly", argv, "exclusive-boot"))
    elif kind == "custom":
        cmds.append(("custom", list(job["custom_cmd"]), "exclusive-ui"))
    else:
        raise ValueError(f"Unknown kind: {kind}")

    return cmds


def _wrap_with_lease(wt: Path, argv: list[str], lease_mode: str, owner: str) -> list[str]:
    if lease_mode == "none":
        return argv
    lease_script = wt / "scripts/device_lease.py"
    if not lease_script.is_file():
        return argv
    return [
        sys.executable,
        str(lease_script),
        "run",
        "--mode",
        lease_mode,
        "--owner",
        owner,
        "--wait",
        "300",
        "--",
        *argv,
    ]


def _decode_output(val: str | bytes | None) -> str:
    if val is None:
        return ""
    if isinstance(val, bytes):
        return val.decode("utf-8", errors="replace")
    return val


def _run_process_group(
    argv: list[str],
    *,
    cwd: Path,
    env: dict[str, str],
    timeout_sec: int,
) -> tuple[int, str, str, str | None]:
    """Run command in its own process group so timeout/Ctrl+C kills lease + grandchildren."""
    proc = subprocess.Popen(
        argv,
        cwd=str(cwd),
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        start_new_session=True,
    )
    try:
        out_b, err_b = proc.communicate(timeout=timeout_sec)
        return proc.returncode, _decode_output(out_b), _decode_output(err_b), None
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except OSError:
            pass
        try:
            out_b, err_b = proc.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except OSError:
                pass
            out_b, err_b = proc.communicate()
        return 124, _decode_output(out_b), _decode_output(err_b), f"timed out after {timeout_sec}s"
    except KeyboardInterrupt:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except OSError:
            pass
        out_b, err_b = proc.communicate()
        return 130, _decode_output(out_b), _decode_output(err_b), "interrupted by KeyboardInterrupt"


def _write_job_report(job: dict, run_dir: Path, stage_results: list[dict]) -> Path:
    report_path = run_dir / "REPORT.md"
    lines = [
        f"# HIL Queue Job Report: `{job['id']}`",
        "",
        f"- Status: **{job['state'].upper()}** (exit_code=`{job['exit_code']}`)",
        f"- Kind: `{job['kind']}` | Tag: `{job['tag']}`",
        f"- Worktree: `{job['worktree']}`",
        f"- Created: `{job['created_at']}` | Started: `{job['started_at']}` | Finished: `{job['finished_at']}`",
    ]
    if job.get("suite"):
        lines.append(f"- Suite: `{job['suite']}`")
    if job.get("probe"):
        lines.append(f"- Probe: `{job['probe']}`")
    if int(job.get("autoreset_sec") or 0) > 0:
        lines.append(f"- HIL Auto-Reset Guard: `{job['autoreset_sec']}s`")
    if job.get("error"):
        lines.append(f"- Error: `{job['error']}`")
    lines.extend([
        "",
        "## Stages",
        "",
        "| Stage | Exit Code | Duration (s) | Command |",
        "|---|---|---|---|",
    ])
    for st in stage_results:
        cmd_preview = " ".join(shlex.quote(a) for a in st["argv"])
        if len(cmd_preview) > 120:
            cmd_preview = cmd_preview[:117] + "..."
        lines.append(
            f"| `{st['stage']}` | `{st['rc']}` | {st['duration_s']:.2f} | `{cmd_preview}` |"
        )

    artifacts = sorted(
        p.name for p in run_dir.iterdir()
        if p.is_file() and p.name not in ("REPORT.md",)
    )
    if artifacts:
        lines.extend(["", "## Artifacts", ""])
        for name in artifacts:
            lines.append(f"- `{name}`")

    report_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return report_path


def run_next_job(
    queue_dir: Path,
    *,
    dry_run: bool = False,
    mock_exec: bool = False,
    no_lease: bool = False,
) -> dict | None:
    """Claim and execute the highest-priority queued job. Returns job dict or None if empty."""
    reclaim_stale_running_jobs(queue_dir, requeue=False)

    claimed: dict | None = None
    with _queue_lock(queue_dir):
        jobs_dir, runs_dir, _ = _queue_paths(queue_dir)
        for job in _list_jobs_unlocked(queue_dir):
            if job.get("state") == "queued":
                claimed = job
                if not dry_run:
                    claimed["state"] = "running"
                    claimed["started_at"] = _utc_now()
                    claimed["worker_pid"] = os.getpid()
                    claimed["worker_host"] = socket.gethostname()
                    run_dir = runs_dir / claimed["id"]
                    run_dir.mkdir(parents=True, exist_ok=True)
                    claimed["run_dir"] = str(run_dir)
                    _atomic_write_json(jobs_dir / f"{claimed['id']}.json", claimed)
                break

    if claimed is None:
        return None

    run_dir = Path(claimed["run_dir"]) if claimed.get("run_dir") else (queue_dir / "runs" / claimed["id"])
    wt = Path(claimed["worktree"])
    stage_specs = build_job_commands(claimed, run_dir)

    if dry_run:
        return {
            "id": claimed["id"],
            "dry_run": True,
            "kind": claimed["kind"],
            "stages": [
                {
                    "stage": name,
                    "lease_mode": "none" if no_lease else lmode,
                    "argv": argv if no_lease else _wrap_with_lease(wt, argv, lmode, f"hil_queue:{claimed['id']}"),
                }
                for name, argv, lmode in stage_specs
            ],
        }

    stage_results: list[dict] = []
    overall_rc = 0
    err_msg: str | None = None

    for stage_name, argv, lease_mode in stage_specs:
        final_argv = argv if (no_lease or mock_exec) else _wrap_with_lease(
            wt, argv, lease_mode, f"hil_queue:{claimed['id']}"
        )
        t0 = time.monotonic()
        stdout_p = run_dir / f"{stage_name}.stdout.log"
        stderr_p = run_dir / f"{stage_name}.stderr.log"

        if mock_exec:
            rc = 0
            out_txt = f"[mock-exec] OK: {' '.join(final_argv)}\n"
            err_txt = ""
            stage_err = None
        else:
            env = dict(os.environ)
            env["OPD_LEASE_OWNER"] = f"hil_queue:{claimed['id']}"
            try:
                rc, out_txt, err_txt, stage_err = _run_process_group(
                    final_argv,
                    cwd=wt,
                    env=env,
                    timeout_sec=int(claimed.get("timeout_sec") or 1800),
                )
            except OSError as exc:
                rc = 127
                out_txt = ""
                err_txt = str(exc) + "\n"
                stage_err = f"exec error: {exc}"

        stdout_p.write_text(out_txt, encoding="utf-8")
        stderr_p.write_text(err_txt, encoding="utf-8")
        dt = time.monotonic() - t0
        stage_results.append({
            "stage": stage_name,
            "argv": final_argv,
            "rc": rc,
            "duration_s": round(dt, 3),
        })
        if rc != 0:
            overall_rc = rc
            err_msg = f"stage '{stage_name}' {stage_err}" if stage_err else f"stage '{stage_name}' exited with rc={rc}"
            break

    claimed["state"] = "passed" if overall_rc == 0 else "failed"
    claimed["exit_code"] = overall_rc
    claimed["finished_at"] = _utc_now()
    claimed["error"] = err_msg
    report_path = _write_job_report(claimed, run_dir, stage_results)
    claimed["report_md"] = str(report_path)

    result_payload = {"job": claimed, "stages": stage_results}
    _atomic_write_json(run_dir / "result.json", result_payload)
    with _queue_lock(queue_dir):
        jobs_dir, _, _ = _queue_paths(queue_dir)
        _atomic_write_json(jobs_dir / f"{claimed['id']}.json", claimed)
    return claimed


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--queue-dir", type=Path, default=DEFAULT_QUEUE_DIR, help="Queue directory (default out/hil-queue)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sp_enq = sub.add_parser("enqueue", help="Enqueue a new HIL verification job")
    sp_enq.add_argument("--kind", choices=VALID_KINDS, default="dev_cycle")
    sp_enq.add_argument("--worktree", type=Path, default=ROOT)
    sp_enq.add_argument("--tag", default="")
    sp_enq.add_argument("--suite", default="")
    sp_enq.add_argument("--probe", default="")
    sp_enq.add_argument("--autoreset", type=int, default=0, help="Opt-in opd-autoreset seconds (0=off, or 60..14400)")
    sp_enq.add_argument("--app", default="", help="Companion app name for hot_deploy jobs")
    sp_enq.add_argument("--bundle", default="", help="Prebuilt bundle/binary path for hot_deploy jobs")
    sp_enq.add_argument("--verify-only", action="store_true", help="Read-only hot_deploy verify mode")
    sp_enq.add_argument("--ui-cmd", default="", help="Optional post-boot/post-deploy UI test command")
    sp_enq.add_argument("--priority", type=int, default=50, help="Lower runs first (default 50)")
    sp_enq.add_argument("--timeout", type=int, default=1800, help="Per-stage timeout seconds (default 1800)")
    sp_enq.add_argument("--json", action="store_true")
    sp_enq.add_argument("rest", nargs=argparse.REMAINDER, help="Optional extra args (or custom command after --)")

    sp_ls = sub.add_parser("list", help="List jobs in the queue")
    sp_ls.add_argument("--state", choices=VALID_STATES, default=None)
    sp_ls.add_argument("--json", action="store_true")

    sp_st = sub.add_parser("status", help="Show queue summary counts")
    sp_st.add_argument("--json", action="store_true")

    sp_rc = sub.add_parser("reclaim", help="Reclaim orphaned running jobs from dead workers")
    sp_rc.add_argument("--requeue", action="store_true")
    sp_rc.add_argument("--json", action="store_true")

    sp_cn = sub.add_parser("cancel", help="Cancel a queued job")
    sp_cn.add_argument("job_id")
    sp_cn.add_argument("--json", action="store_true")

    sp_one = sub.add_parser("run-one", help="Execute the next queued job once")
    sp_one.add_argument("--dry-run", action="store_true")
    sp_one.add_argument("--mock-exec", action="store_true")
    sp_one.add_argument("--no-lease", action="store_true")
    sp_one.add_argument("--json", action="store_true")

    sp_wk = sub.add_parser("worker", help="Continuously drain queued jobs")
    sp_wk.add_argument("--poll", type=float, default=5.0, help="Poll interval seconds when idle")
    sp_wk.add_argument("--max-jobs", type=int, default=0, help="Stop after N jobs (0=run until Ctrl+C)")
    sp_wk.add_argument("--drain", action="store_true", help="Exit once queue becomes empty")
    sp_wk.add_argument("--mock-exec", action="store_true")
    sp_wk.add_argument("--no-lease", action="store_true")

    sp_rep = sub.add_parser("report", help="Print a job's Markdown report")
    sp_rep.add_argument("job_id")

    args = ap.parse_args()
    qdir = args.queue_dir

    if args.cmd == "enqueue":
        rest = list(args.rest)
        if rest and rest[0] == "--":
            rest = rest[1:]
        custom_cmd = rest if args.kind == "custom" else []
        extra_args = [] if args.kind == "custom" else rest
        job = enqueue_job(
            qdir,
            kind=args.kind,
            worktree=args.worktree,
            tag=args.tag,
            suite=args.suite,
            probe=args.probe,
            autoreset_sec=args.autoreset,
            app=args.app,
            bundle=args.bundle,
            verify_only=args.verify_only,
            ui_cmd=args.ui_cmd,
            custom_cmd=custom_cmd,
            priority=args.priority,
            timeout_sec=args.timeout,
            extra_args=extra_args,
        )
        if args.json:
            print(json.dumps(job, indent=2))
        else:
            print(f"Enqueued {job['id']} (kind={job['kind']} prio={job['priority']} tag={job['tag']})")
        return 0

    if args.cmd == "reclaim":
        reclaimed = reclaim_stale_running_jobs(qdir, requeue=args.requeue)
        if args.json:
            print(json.dumps({"reclaimed": reclaimed}, indent=2))
        else:
            print(f"Reclaimed {len(reclaimed)} stale job(s): {', '.join(reclaimed) or '(none)'}")
        return 0

    if args.cmd == "list":
        reclaim_stale_running_jobs(qdir, requeue=False)
        with _queue_lock(qdir):
            jobs = _list_jobs_unlocked(qdir)
        if args.state:
            jobs = [j for j in jobs if j.get("state") == args.state]
        if args.json:
            print(json.dumps(jobs, indent=2))
        else:
            if not jobs:
                print("(queue empty)")
            for j in jobs:
                target = j.get("suite") or j.get("probe") or j.get("app") or j["kind"]
                print(
                    f"{j['id']:36s} {j['state']:9s} p={j['priority']:2d} {j['kind']:10s} "
                    f"target={target} rc={j.get('exit_code')}"
                )
        return 0

    if args.cmd == "status":
        reclaim_stale_running_jobs(qdir, requeue=False)
        with _queue_lock(qdir):
            jobs = _list_jobs_unlocked(qdir)
        counts = {st: sum(1 for j in jobs if j.get("state") == st) for st in VALID_STATES}
        payload = {"queue_dir": str(qdir), "total": len(jobs), "counts": counts}
        if args.json:
            print(json.dumps(payload, indent=2))
        else:
            parts = " ".join(f"{k}={v}" for k, v in counts.items())
            print(f"HIL Queue ({qdir}): total={len(jobs)} ({parts})")
        return 0

    if args.cmd == "cancel":
        job = cancel_job(qdir, args.job_id)
        if args.json:
            print(json.dumps(job, indent=2))
        else:
            print(f"Cancelled {job['id']}")
        return 0

    if args.cmd == "run-one":
        res = run_next_job(qdir, dry_run=args.dry_run, mock_exec=args.mock_exec, no_lease=args.no_lease)
        if res is None:
            if args.json:
                print(json.dumps({"empty": True}))
            else:
                print("No queued jobs.")
            return 0
        if args.json:
            print(json.dumps(res, indent=2))
        else:
            print(f"Job {res['id']}: state={res.get('state', 'dry-run')} rc={res.get('exit_code', 0)}")
            if res.get("report_md"):
                print(f"Report: {res['report_md']}")
        return 0 if (args.dry_run or res.get("exit_code") == 0) else 4

    if args.cmd == "worker":
        ran = 0
        try:
            while True:
                res = run_next_job(qdir, mock_exec=args.mock_exec, no_lease=args.no_lease)
                if res is not None:
                    ran += 1
                    print(f"[hil-worker] {res['id']} -> {res['state']} (rc={res['exit_code']})", flush=True)
                    if res.get("exit_code") == 130:
                        break
                    if args.max_jobs > 0 and ran >= args.max_jobs:
                        break
                    continue
                if args.drain:
                    break
                time.sleep(max(0.2, args.poll))
        except KeyboardInterrupt:
            pass
        return 0

    if args.cmd == "report":
        with _queue_lock(qdir):
            jobs_dir, _, _ = _queue_paths(qdir)
            jp = jobs_dir / f"{args.job_id}.json"
            if not jp.is_file():
                raise SystemExit(f"Job not found: {args.job_id}")
            job = _load_job(jp)
        rp = Path(job["report_md"]) if job.get("report_md") else None
        if not rp or not rp.is_file():
            raise SystemExit(f"Report not yet generated for {args.job_id}")
        sys.stdout.write(rp.read_text(encoding="utf-8"))
        return 0

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
