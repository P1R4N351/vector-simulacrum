"""Tests for maintain.py, scorecard.py idempotency, setup_mujoco_401.sh, and run_in_ct.sh."""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from typing import Any, List, Sequence

import _common  # noqa: E402

ROOT = _common.ROOT
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

sys.path.insert(0, str(ROOT / "evidence" / "accuracy-scorecard"))

import maintain  # noqa: E402
import scorecard  # noqa: E402


def _make_fake_root(tmp: Path, with_web_modules: bool = True) -> Path:
    """Create minimal isolated root layout for testing maintain.run_maintain."""
    root = tmp / "repo"
    (root / "env").mkdir(parents=True)
    (root / "web" / "tools").mkdir(parents=True)
    (root / "evidence" / "accuracy-scorecard").mkdir(parents=True)
    (root / "tests").mkdir(parents=True)
    for rel in (
        "env/setup_mujoco_401.sh",
        "web/tools/export_model.py",
        "evidence/accuracy-scorecard/scorecard.py",
        "pinned_run.py",
        "tests/run_all.py",
        "web/package.json",
    ):
        (root / rel).write_text("# stub\n", encoding="utf-8")
    if with_web_modules:
        (root / "web" / "node_modules").mkdir()
    venv_py = tmp / "venv" / "bin" / "python"
    venv_py.parent.mkdir(parents=True)
    venv_py.write_text("#!/bin/sh\n", encoding="utf-8")
    return root


class MaintainStateMachine(unittest.TestCase):
    def test_check_distinguishes_setup_error_drift_and_test_fail(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = _make_fake_root(Path(td))
            venv = Path(td) / "venv"
            calls: List[List[str]] = []

            def run_setup_fail(cmd: Sequence[str], _cwd: Path) -> Any:
                calls.append(list(cmd))
                if "export_model.py" in " ".join(cmd):
                    return SimpleNamespace(returncode=3, stdout="", stderr="missing simulacrum")
                return SimpleNamespace(returncode=0, stdout="ok", stderr="")

            res_setup = maintain.run_maintain(root=root, venv=venv, heal=False, runner=run_setup_fail)
            self.assertEqual(res_setup["verdict"], "SETUP-ERROR")
            self.assertEqual(res_setup["exit_code"], maintain.EXIT_SETUP)

            def run_drift(cmd: Sequence[str], _cwd: Path) -> Any:
                if "scorecard.py" in " ".join(cmd):
                    return SimpleNamespace(returncode=1, stdout="", stderr="out of date")
                return SimpleNamespace(returncode=0, stdout="ok", stderr="")

            res_drift = maintain.run_maintain(root=root, venv=venv, heal=False, runner=run_drift)
            self.assertEqual(res_drift["verdict"], "DRIFT")
            self.assertEqual(res_drift["exit_code"], maintain.EXIT_DRIFT)

            def run_test_fail(cmd: Sequence[str], _cwd: Path) -> Any:
                if "pinned_run.py" in " ".join(cmd):
                    return SimpleNamespace(returncode=7, stdout="1 failed", stderr="")
                return SimpleNamespace(returncode=0, stdout="ok", stderr="")

            res_fail = maintain.run_maintain(root=root, venv=venv, heal=False, runner=run_test_fail)
            self.assertEqual(res_fail["verdict"], "TEST-FAIL")
            self.assertEqual(res_fail["exit_code"], maintain.EXIT_TEST)

    def test_heal_converges_and_second_run_is_noop(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = _make_fake_root(Path(td), with_web_modules=False)
            venv = Path(td) / "venv"
            stale = {"exports": True, "scorecard": True}

            def run_heal(cmd: Sequence[str], _cwd: Path) -> Any:
                joined = " ".join(cmd)
                if "export_model.py" in joined:
                    if "--check" in cmd:
                        return SimpleNamespace(returncode=1 if stale["exports"] else 0, stdout="", stderr="")
                    stale["exports"] = False
                    return SimpleNamespace(returncode=0, stdout="wrote", stderr="")
                if "scorecard.py" in joined:
                    if "--check" in cmd:
                        return SimpleNamespace(returncode=1 if stale["scorecard"] else 0, stdout="", stderr="")
                    stale["scorecard"] = False
                    return SimpleNamespace(returncode=0, stdout="wrote", stderr="")
                return SimpleNamespace(returncode=0, stdout="ok", stderr="")

            first = maintain.run_maintain(root=root, venv=venv, heal=True, skip_web=True, runner=run_heal)
            self.assertEqual(first["exit_code"], maintain.EXIT_OK)
            self.assertEqual(first["verdict"], "HEALED")
            self.assertEqual(first["healed_steps"], ["exports", "scorecard"])

            second = maintain.run_maintain(root=root, venv=venv, heal=True, skip_web=True, runner=run_heal)
            self.assertEqual(second["exit_code"], maintain.EXIT_OK)
            self.assertEqual(second["verdict"], "CONVERGED")
            self.assertEqual(second["healed_steps"], [])


class ScorecardIdempotency(unittest.TestCase):
    def test_reconcile_csv_detects_drift_and_preserves_mtime(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            csv_path = Path(td) / "scorecard.csv"
            rendered = "domain,metric\na,1\n"
            self.assertEqual(scorecard.reconcile_csv(csv_path, rendered, check=True), 1)
            self.assertEqual(scorecard.reconcile_csv(csv_path, rendered, check=False), 0)
            self.assertEqual(scorecard.reconcile_csv(csv_path, rendered, check=True), 0)
            mtime_before = csv_path.stat().st_mtime_ns
            self.assertEqual(scorecard.reconcile_csv(csv_path, rendered, check=False), 0)
            self.assertEqual(csv_path.stat().st_mtime_ns, mtime_before)
            self.assertEqual(scorecard.reconcile_csv(csv_path, rendered + "b,2\n", check=True), 1)

    @unittest.skipUnless(_common.HAVE_MUJOCO, _common.SKIP_REASON)
    def test_scorecard_check_detects_drift_and_preserves_mtime(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tree = Path(td) / "sc"
            (tree / "evidence" / "accuracy-scorecard").mkdir(parents=True)
            shutil.copy2(ROOT / "evidence" / "accuracy-scorecard" / "scorecard.py",
                         tree / "evidence" / "accuracy-scorecard" / "scorecard.py")
            shutil.copy2(ROOT / "evidence" / "accuracy-scorecard" / "scorecard.csv",
                         tree / "evidence" / "accuracy-scorecard" / "scorecard.csv")
            # Symlink read-only inputs and simulacrum so scorecard.py runs against isolated scorecard.csv.
            (tree / "simulacrum").symlink_to(ROOT / "simulacrum")
            (tree / "parameters.json").symlink_to(ROOT / "parameters.json")
            for sub in ROOT.joinpath("evidence").iterdir():
                if sub.name != "accuracy-scorecard":
                    (tree / "evidence" / sub.name).symlink_to(sub)

            script = tree / "evidence" / "accuracy-scorecard" / "scorecard.py"
            csv_path = tree / "evidence" / "accuracy-scorecard" / "scorecard.csv"
            env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
            chk0 = subprocess.run([sys.executable, str(script), "--check"], cwd=str(tree), env=env, capture_output=True, text=True)
            self.assertEqual(chk0.returncode, 0, chk0.stdout + chk0.stderr)

            mtime_before = csv_path.stat().st_mtime_ns
            run_idemp = subprocess.run([sys.executable, str(script)], cwd=str(tree), env=env, capture_output=True, text=True)
            self.assertEqual(run_idemp.returncode, 0, run_idemp.stderr)
            self.assertEqual(csv_path.stat().st_mtime_ns, mtime_before)

            csv_path.write_text(csv_path.read_text(encoding="utf-8") + "drift,row,split,0,a,b,c\n", encoding="utf-8")
            chk1 = subprocess.run([sys.executable, str(script), "--check"], cwd=str(tree), env=env, capture_output=True, text=True)
            self.assertEqual(chk1.returncode, 1)


class ShellScriptsHardening(unittest.TestCase):
    def test_setup_mujoco_401_rejects_bad_args_and_reclaims_stale_lock(self) -> None:
        setup_sh = ROOT / "env" / "setup_mujoco_401.sh"
        bad = subprocess.run(["bash", str(setup_sh), "--unknown"], capture_output=True, text=True)
        self.assertEqual(bad.returncode, 2)

        with tempfile.TemporaryDirectory() as td:
            venv = Path(td) / "broken-venv"
            venv.mkdir()
            lock = Path(td) / "broken-venv.lock"
            lock.mkdir()
            (lock / "pid").write_text("99999999\n", encoding="utf-8")
            fail = subprocess.run(["bash", str(setup_sh), "--venv", str(venv), "--no-borrow"], capture_output=True, text=True)
            self.assertEqual(fail.returncode, 3)
            self.assertFalse(lock.exists())

    def test_run_in_ct_ssh_failover_and_fast_fail_on_test_error(self) -> None:
        run_sh = ROOT / "run_in_ct.sh"
        with tempfile.TemporaryDirectory() as td:
            bin_dir = Path(td) / "bin"
            bin_dir.mkdir()
            log_file = Path(td) / "ssh_calls.log"
            fake_ssh = bin_dir / "ssh"
            fake_ssh.write_text(
                "#!/usr/bin/env python3\n"
                "import os, pathlib, sys\n"
                "log = pathlib.Path(os.environ['SSH_CALL_LOG'])\n"
                "host = [a for a in sys.argv[1:] if a in ('dead-host', 'busy-host', 'fail-host', 'good-host')][0]\n"
                "with log.open('a', encoding='utf-8') as f: f.write(host + '\\n')\n"
                "sys.exit({'dead-host': 255, 'busy-host': 75, 'fail-host': 7, 'good-host': 0}[host])\n",
                encoding="utf-8",
            )
            fake_ssh.chmod(0o755)
            env = dict(os.environ, PATH=f"{bin_dir}:{os.environ.get('PATH', '')}", SSH_CALL_LOG=str(log_file))
            env.update({"CAULDRON_MODE": "ssh", "CAULDRON_SSH_TARGETS": "dead-host,busy-host,good-host"})
            res_ok = subprocess.run(["bash", str(run_sh), "smoke.py"], env=env, capture_output=True, text=True)
            self.assertEqual(res_ok.returncode, 0, res_ok.stderr)
            self.assertEqual(log_file.read_text(encoding="utf-8").splitlines(), ["dead-host", "busy-host", "good-host"])

            log_file.write_text("", encoding="utf-8")
            env["CAULDRON_SSH_TARGETS"] = "fail-host,good-host"
            res_fail = subprocess.run(["bash", str(run_sh), "smoke.py"], env=env, capture_output=True, text=True)
            self.assertEqual(res_fail.returncode, 7)
            self.assertEqual(log_file.read_text(encoding="utf-8").splitlines(), ["fail-host"])


if __name__ == "__main__":
    unittest.main()
