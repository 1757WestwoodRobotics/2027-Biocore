from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass

from pykit.logger import Logger
from wpilib import RobotController


@dataclass(slots=True)
class _TraceFrame:
    name: str
    start_ns: int
    inner_start_ns: int
    child_ns: int = 0
    step_child_ns: int = 0


_stack: list[_TraceFrame] = []
_last_cycle: int = -1
_cycle_totals_ms: dict[str, float] = {}


def _record_cycle_ms(key: str, elapsed_ns: int) -> None:
    global _last_cycle  # pylint: disable=global-statement
    cycle = Logger.cycle_count
    if cycle != _last_cycle:
        _cycle_totals_ms.clear()
        _last_cycle = cycle
    total_ms = _cycle_totals_ms.get(key, 0.0) + max(0, elapsed_ns) / 1_000_000.0
    _cycle_totals_ms[key] = total_ms
    Logger.record_output(key, total_ms)


def _current_path() -> str:
    return "/".join(frame.name for frame in _stack)


def clear() -> None:
    """Clear active trace frames and per-cycle accumulators."""
    global _last_cycle  # pylint: disable=global-statement
    _stack.clear()
    _cycle_totals_ms.clear()
    _last_cycle = -1


def reset_outer(prefix: str) -> None:
    """Replace the active trace stack with a single outer section (legacy helper)."""
    now = RobotController.get_time()
    _stack.clear()
    _stack.append(_TraceFrame(name=prefix, start_ns=now, inner_start_ns=now))


def reset() -> None:
    """Reset the inner step timer on the active trace frame."""
    if not _stack:
        return
    frame = _stack[-1]
    frame.inner_start_ns = RobotController.get_time()
    frame.step_child_ns = 0


def record(action: str) -> None:
    """Log elapsed exclusive milliseconds since the previous mark on the active frame."""
    if not _stack:
        return
    now = RobotController.get_time()
    frame = _stack[-1]
    step_ns = max(0, (now - frame.inner_start_ns) - frame.step_child_ns)
    _record_cycle_ms(f"LogTracer/{_current_path()}/{action}MS", step_ns)
    frame.inner_start_ns = now
    frame.step_child_ns = 0


def record_total() -> None:
    """Log total inclusive milliseconds for the top frame without popping it."""
    if not _stack:
        return
    now = RobotController.get_time()
    frame = _stack[-1]
    _record_cycle_ms(f"LogTracer/{_current_path()}/TotalMS", now - frame.start_ns)


@contextmanager
def trace(prefix: str) -> Iterator[None]:
    """Push a nested trace span onto the call stack and log its TotalMS on exit."""
    now = RobotController.get_time()
    _stack.append(_TraceFrame(name=prefix, start_ns=now, inner_start_ns=now))
    try:
        yield
    finally:
        end = RobotController.get_time()
        path = _current_path()
        frame = _stack.pop()
        total_ns = max(0, end - frame.start_ns)
        _record_cycle_ms(f"LogTracer/{path}/TotalMS", total_ns)
        if _stack:
            parent = _stack[-1]
            parent.child_ns += total_ns
            parent.step_child_ns += total_ns
