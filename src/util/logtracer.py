from collections.abc import Iterator
from contextlib import contextmanager

from pykit.logger import Logger
from wpilib import RobotController

_inner_start: int = 0
_outer_start: int = 0
_prefix: str = ""


def reset_outer(prefix: str) -> None:
    """Start timing an outer traced section."""
    global _outer_start, _prefix  # pylint: disable=global-statement
    _outer_start = RobotController.get_time()
    _prefix = prefix
    reset()


def reset() -> None:
    """Reset the inner step timer."""
    global _inner_start  # pylint: disable=global-statement
    _inner_start = RobotController.get_time()


def record(action: str) -> None:
    """Log elapsed milliseconds since the previous inner mark."""
    global _inner_start  # pylint: disable=global-statement
    now = RobotController.get_time()
    Logger.record_output(
        f"LogTracer/{_prefix}/{action}MS", (now - _inner_start) / 1_000_000.0
    )
    _inner_start = now


def record_total() -> None:
    """Log total elapsed milliseconds since `reset_outer`."""
    now = RobotController.get_time()
    Logger.record_output(
        f"LogTracer/{_prefix}/TotalMS", (now - _outer_start) / 1_000_000.0
    )


@contextmanager
def trace(prefix: str) -> Iterator[None]:
    """Context manager that resets an outer trace block and logs TotalMS on exit."""
    reset_outer(prefix)
    try:
        yield
    finally:
        record_total()
