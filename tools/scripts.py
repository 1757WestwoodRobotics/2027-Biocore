from datetime import datetime
from pathlib import Path
import subprocess
import sys

_REPO_ROOT = Path(__file__).resolve().parent.parent
_SRC_DIR = str(_REPO_ROOT / "src")
_TOOLS_DIR = str(_REPO_ROOT / "tools")


def _run_module(module: str, *args: str, cwd: Path | None = None) -> None:
    raise SystemExit(
        subprocess.call(
            [sys.executable, "-m", module, *args, *sys.argv[1:]],
            cwd=cwd,
        )
    )


def _run(*args: str) -> None:
    _run_module("robotpy", "--main", _SRC_DIR, *args)


def _pre_deploy_event_hook() -> None:
    branch = subprocess.run(
        ["git", "rev-parse", "--abbrev-ref", "HEAD"],
        cwd=_REPO_ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    if branch.returncode != 0 or not branch.stdout.strip().startswith("event"):
        return

    subprocess.run(["git", "add", "-A"], cwd=_REPO_ROOT, check=True)
    has_changes = (
        subprocess.run(
            ["git", "diff", "--cached", "--quiet"],
            cwd=_REPO_ROOT,
            check=False,
        ).returncode
        != 0
    )
    if not has_changes:
        return

    timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    subprocess.run(
        ["git", "commit", "-m", f"Update at {timestamp}"],
        cwd=_REPO_ROOT,
        check=True,
    )


def sim() -> None:
    _run("sim")


def sim_nogui() -> None:
    _run("sim", "--nogui")


def sim_nogui_ds() -> None:
    _run("sim", "--nogui", "--ds-socket")


def deploy() -> None:
    _pre_deploy_event_hook()
    _run("deploy")


def watch() -> None:
    _run("watch")


def format_code() -> None:
    _run_module("black", _SRC_DIR, _TOOLS_DIR, cwd=_REPO_ROOT)


def format_check() -> None:
    _run_module("black", "--check", _SRC_DIR, _TOOLS_DIR, cwd=_REPO_ROOT)


def lint() -> None:
    src_root = _REPO_ROOT / "src"
    files = sorted(
        str(p)
        for p in src_root.rglob("*.py")
        if not any(part.startswith(".") for part in p.relative_to(src_root).parts)
    )
    _run_module("pylint", *files, cwd=_REPO_ROOT)


def typecheck() -> None:
    _run_module("mypy", _SRC_DIR, _TOOLS_DIR, cwd=_REPO_ROOT)


def test() -> None:
    _run_module("pytest", "-v", cwd=_REPO_ROOT)
