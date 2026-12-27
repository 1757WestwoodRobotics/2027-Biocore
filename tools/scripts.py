from datetime import datetime
from pathlib import Path
import subprocess
import sys

_REPO_ROOT = Path(__file__).resolve().parent.parent
_SRC_DIR = str(_REPO_ROOT / "src")


def _run(*args: str) -> None:
    raise SystemExit(
        subprocess.call(
            [sys.executable, "-m", "robotpy", "--main", _SRC_DIR, *args, *sys.argv[1:]]
        )
    )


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
