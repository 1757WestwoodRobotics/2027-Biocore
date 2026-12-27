from collections.abc import Iterator
from contextlib import contextmanager

from pykit.logger import Logger
from wpilib import RobotController

_INNER_START: int = 0
_OUTER_START: int = 0
_PREFIX: str = ""


def reset_outer(prefix: str) -> None:
    """Start timing an outer traced section."""
    global _OUTER_START, _PREFIX  # pylint: disable=global-statement
    _OUTER_START = RobotController.get_monotonic_time()
    _PREFIX = prefix
    reset()


def reset() -> None:
    """Reset the inner step timer."""
    global _INNER_START  # pylint: disable=global-statement
    _INNER_START = RobotController.get_monotonic_time()


def record(action: str) -> None:
    """Log elapsed milliseconds since the previous inner mark."""
    global _INNER_START  # pylint: disable=global-statement
    now = RobotController.get_monotonic_time()
    Logger.record_output(
        f"LogTracer/{_PREFIX}/{action}MS", (now - _INNER_START) / 1_000_000.0
    )
    _INNER_START = now


def record_total() -> None:
    """Log total elapsed milliseconds since `reset_outer`."""
    now = RobotController.get_monotonic_time()
    Logger.record_output(
        f"LogTracer/{_PREFIX}/TotalMS", (now - _OUTER_START) / 1_000_000.0
    )


@contextmanager
def trace(prefix: str) -> Iterator[None]:
    """Context manager that resets an outer trace block and logs TotalMS on exit."""
    reset_outer(prefix)
    try:
        yield
    finally:
        record_total()
