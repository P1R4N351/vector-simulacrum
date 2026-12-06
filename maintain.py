#!/usr/bin/env python3
"""Self-healing, self-correcting, idempotent maintenance runner for vector-simulacrum.

    python3 maintain.py --check [--venv DIR] [--skip-web] [--skip-tests] [--json]
    python3 maintain.py --heal  [--venv DIR] [--skip-web] [--skip-tests] [--json]

Exit codes:
  0  CONVERGED: environment, exports, scorecard, and enabled tests passed
  1  DRIFT: --check found stale generated exports or scorecard CSV
  2  USAGE: invalid CLI arguments
  3  SETUP-ERROR: missing/broken interpreter, venv, script, or tool failure
  7  TEST-FAIL: Python or web test suite failed
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence

HERE = Path(__file__).resolve().parent
EXIT_OK, EXIT_DRIFT, EXIT_USAGE, EXIT_SETUP, EXIT_TEST = 0, 1, 2, 3, 7
DEFAULT_VENV = Path(os.environ.get("VECTOR_MUJOCO_VENV", str(Path.home() / ".cache" / "vector-simulacrum" / "mujoco-401")))


def _default_run(cmd: Sequence[str], cwd: Path, timeout_s: int = 300) -> subprocess.CompletedProcess[str]:
    """Run one bounded subprocess without shell interpolation."""
    assert len(cmd) > 0 and cwd.is_dir(), "command and existing cwd required"
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    return subprocess.run(list(cmd), cwd=str(cwd), env=env, capture_output=True, text=True, timeout=timeout_s, check=False)


def _check_venv(root: Path, venv: Path, heal: bool, runner: Callable[..., Any]) -> Dict[str, Any]:
    """Verify (or self-heal with --heal) the pinned MuJoCo 4.0.1 virtual environment."""
    py = venv / "bin" / "python"
    if heal:
        setup_sh = root / "env" / "setup_mujoco_401.sh"
        if not setup_sh.is_file():
            return {"ok": False, "code": EXIT_SETUP, "verdict": "SETUP-ERROR", "detail": f"missing {setup_sh}", "healed": False}
        existed = venv.exists()
        res = runner(["bash", str(setup_sh), "--venv", str(venv), "--no-borrow", "--heal"], root)
        if res.returncode != 0:
            return {"ok": False, "code": EXIT_SETUP, "verdict": "SETUP-ERROR",
                    "detail": (res.stderr or res.stdout).strip()[-240:] or f"setup_mujoco_401 exited {res.returncode}", "healed": False}
        healed = (not existed) or ("self-healed:" in (res.stderr or "") + (res.stdout or ""))
        return {"ok": True, "code": EXIT_OK, "verdict": "HEALED" if healed else "CONVERGED", "detail": str(venv), "healed": healed}
    if not py.is_file():
        return {"ok": False, "code": EXIT_SETUP, "verdict": "SETUP-ERROR", "detail": f"missing venv python: {py}", "healed": False}
    res = runner([str(py), "-m", "simulacrum.mujoco_pin"], root)
    if res.returncode != 0:
        return {"ok": False, "code": EXIT_SETUP, "verdict": "SETUP-ERROR",
                "detail": (res.stderr or res.stdout).strip()[-240:] or f"mujoco_pin exited {res.returncode}", "healed": False}
    return {"ok": True, "code": EXIT_OK, "verdict": "CONVERGED", "detail": str(venv), "healed": False}


def _reconcile_artifact(
    name: str,
    root: Path,
    py: Path,
    rel_script: str,
    check_args: Sequence[str],
    heal_args: Sequence[str],
    heal: bool,
    runner: Callable[..., Any],
) -> Dict[str, Any]:
    """Check one derived artifact and self-correct it only when drifted."""
    script = root / rel_script
    if not script.is_file():
        return {"name": name, "ok": False, "code": EXIT_SETUP, "verdict": "SETUP-ERROR", "detail": f"missing {script}", "healed": False}
    chk = runner([str(py), str(script), *check_args], root)
    if chk.returncode == 0:
        return {"name": name, "ok": True, "code": EXIT_OK, "verdict": "CONVERGED", "detail": "up to date", "healed": False}
    if chk.returncode != 1:
        return {"name": name, "ok": False, "code": EXIT_SETUP, "verdict": "SETUP-ERROR",
                "detail": (chk.stderr or chk.stdout).strip()[-240:] or f"check exited {chk.returncode}", "healed": False}
    if not heal:
        return {"name": name, "ok": False, "code": EXIT_DRIFT, "verdict": "DRIFT",
                "detail": (chk.stderr or chk.stdout).strip()[-240:] or f"{name} out of date", "healed": False}
    fix = runner([str(py), str(script), *heal_args], root)
    if fix.returncode != 0:
        return {"name": name, "ok": False, "code": EXIT_SETUP, "verdict": "SETUP-ERROR",
                "detail": (fix.stderr or fix.stdout).strip()[-240:] or f"heal exited {fix.returncode}", "healed": False}
    rechk = runner([str(py), str(script), *check_args], root)
    if rechk.returncode != 0:
        code = EXIT_DRIFT if rechk.returncode == 1 else EXIT_SETUP
        return {"name": name, "ok": False, "code": code, "verdict": "DRIFT" if code == EXIT_DRIFT else "SETUP-ERROR",
                "detail": f"post-heal check exited {rechk.returncode}", "healed": False}
    return {"name": name, "ok": True, "code": EXIT_OK, "verdict": "HEALED", "detail": "re-generated and verified", "healed": True}


def _run_python_tests(root: Path, py: Path, runner: Callable[..., Any], require_training: bool = False) -> Dict[str, Any]:
    """Execute pinned_run.py tests/run_all.py and map env vs test vs setup failures cleanly."""
    if not (root / "pinned_run.py").is_file() or not (root / "tests" / "run_all.py").is_file():
        return {"ok": False, "code": EXIT_SETUP, "verdict": "SETUP-ERROR", "detail": "missing test runner files"}
    cmd = [str(py), "pinned_run.py", "tests/run_all.py"]
    if require_training:
        cmd.append("--require-mujoco")
    res = runner(cmd, root)
    if res.returncode == 0:
        return {"ok": True, "code": EXIT_OK, "verdict": "PASS", "detail": "python suite green"}
    if res.returncode in (2, 3):
        return {"ok": False, "code": EXIT_SETUP, "verdict": "SETUP-ERROR",
                "detail": (res.stderr or res.stdout).strip()[-240:] or f"runner exited {res.returncode}"}
    if res.returncode == 7:
        return {"ok": False, "code": EXIT_TEST, "verdict": "TEST-FAIL",
                "detail": (res.stdout or res.stderr).strip()[-240:] or "python tests failed"}
    return {"ok": False, "code": EXIT_SETUP, "verdict": "SETUP-ERROR",
            "detail": (res.stderr or res.stdout).strip()[-240:] or f"unexpected exit {res.returncode}"}


def _run_web_tests(root: Path, runner: Callable[..., Any]) -> Dict[str, Any]:
    """Execute web unit tests if node_modules are installed, else report SETUP-ERROR."""
    web_dir = root / "web"
    if not (web_dir / "package.json").is_file():
        return {"ok": False, "code": EXIT_SETUP, "verdict": "SETUP-ERROR", "detail": "missing web/package.json"}
    if not shutil.which("npm"):
        return {"ok": False, "code": EXIT_SETUP, "verdict": "SETUP-ERROR", "detail": "npm not found"}
    if not (web_dir / "node_modules").is_dir():
        return {"ok": False, "code": EXIT_SETUP, "verdict": "SETUP-ERROR", "detail": "missing web/node_modules"}
    res = runner(["npm", "--prefix", "web", "test"], root)
    if res.returncode == 0:
        return {"ok": True, "code": EXIT_OK, "verdict": "PASS", "detail": "web suite green"}
    return {"ok": False, "code": EXIT_TEST, "verdict": "TEST-FAIL",
            "detail": (res.stdout or res.stderr).strip()[-240:] or f"npm test exited {res.returncode}"}


def run_maintain(
    *,
    root: Path = HERE,
    venv: Path = DEFAULT_VENV,
    heal: bool = False,
    skip_web: bool = False,
    skip_tests: bool = False,
    require_mujoco: bool = False,
    runner: Callable[..., Any] = _default_run,
) -> Dict[str, Any]:
    """Run full idempotent check or self-healing pass and return structured summary."""
    assert root.is_dir() and callable(runner), "valid root directory and callable runner required"
    py = venv / "bin" / "python"
    healed_steps: List[str] = []
    steps: Dict[str, Any] = {}
    v_res = _check_venv(root, venv, heal, runner)
    steps["venv"] = v_res
    if v_res.get("healed"):
        healed_steps.append("venv")
    if not v_res["ok"]:
        return {"converged": False, "verdict": v_res["verdict"], "exit_code": v_res["code"],
                "healed_steps": healed_steps, "steps": steps}

    artifacts = [
        ("exports", "web/tools/export_model.py", ("--check",), ()),
        ("scorecard", "evidence/accuracy-scorecard/scorecard.py", ("--check",), ()),
    ]
    for name, rel_script, chk_args, fix_args in artifacts:
        a_res = _reconcile_artifact(name, root, py, rel_script, chk_args, fix_args, heal, runner)
        steps[name] = a_res
        if a_res.get("healed"):
            healed_steps.append(name)
        if not a_res["ok"]:
            return {"converged": False, "verdict": a_res["verdict"], "exit_code": a_res["code"],
                    "healed_steps": healed_steps, "steps": steps}

    if not skip_tests:
        py_res = _run_python_tests(root, py, runner, require_training=require_mujoco)
        steps["python_tests"] = py_res
        if not py_res["ok"]:
            return {"converged": False, "verdict": py_res["verdict"], "exit_code": py_res["code"],
                    "healed_steps": healed_steps, "steps": steps}
        if not skip_web:
            web_res = _run_web_tests(root, runner)
            steps["web_tests"] = web_res
            if not web_res["ok"]:
                return {"converged": False, "verdict": web_res["verdict"], "exit_code": web_res["code"],
                        "healed_steps": healed_steps, "steps": steps}

    verdict = "HEALED" if healed_steps else "CONVERGED"
    return {"converged": True, "verdict": verdict, "exit_code": EXIT_OK, "healed_steps": healed_steps, "steps": steps}


def _parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="Verify state only without modifying files")
    mode.add_argument("--heal", action="store_true", help="Self-heal missing/stale venv and artifacts before verifying")
    parser.add_argument("--venv", type=Path, default=DEFAULT_VENV, help="Persistent MuJoCo 4.0.1 venv path")
    parser.add_argument("--root", type=Path, default=HERE, help="Workspace root directory")
    parser.add_argument("--skip-web", action="store_true", help="Skip web npm test check")
    parser.add_argument("--skip-tests", action="store_true", help="Skip Python and web test suites")
    parser.add_argument("--require-mujoco", action="store_true", help="Pass --require-mujoco to tests/run_all.py")
    parser.add_argument("--json", action="store_true", help="Emit single-line JSON report only")
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    """CLI entrypoint."""
    args = _parse_args(argv)
    summary = run_maintain(
        root=args.root.resolve(),
        venv=args.venv.expanduser().resolve(),
        heal=bool(args.heal),
        skip_web=bool(args.skip_web),
        skip_tests=bool(args.skip_tests),
        require_mujoco=bool(args.require_mujoco),
    )
    if args.json:
        print(json.dumps(summary, sort_keys=True))
    else:
        print("MAINTAIN " + json.dumps(summary, sort_keys=True))
    return int(summary["exit_code"])


if __name__ == "__main__":
    sys.exit(main())
