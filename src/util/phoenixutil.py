from collections import defaultdict
from collections.abc import Callable
import time

from phoenix6 import BaseStatusSignal, CANBus
from phoenix6.status_code import StatusCode

_registered_signals: dict[CANBus, list[BaseStatusSignal]] = defaultdict(list)


def try_until_ok(
    attempts: int, command: Callable[[], StatusCode], label: str = ""
) -> None:
    """Retry a Phoenix6 configuration call up to `attempts` times until it succeeds."""
    if attempts <= 0:
        raise ValueError("attempts must be greater than 0")

    start = time.monotonic()
    last_code = StatusCode.OK
    for attempt in range(attempts):
        last_code = command()
        if last_code.is_ok():
            if attempt > 0:
                elapsed_ms = (time.monotonic() - start) * 1000
                print(
                    f"[CAN Config] {label}: OK after {attempt + 1} attempts ({elapsed_ms:.0f}ms)"
                )
            return
    elapsed_ms = (time.monotonic() - start) * 1000
    print(
        f"[CAN Config] WARNING: {label}: FAILED all {attempts} attempts ({elapsed_ms:.0f}ms) "
        + "- last status: {last_code}"
    )


def register_signals(canbus: CANBus, *signals: BaseStatusSignal) -> None:
    """Register Phoenix6 status signals for batch refresh per CAN bus."""
    _registered_signals[canbus].extend(signals)


def update_signals() -> None:
    """Refresh all registered Phoenix6 status signals."""
    for signals in _registered_signals.values():
        BaseStatusSignal.refresh_all(signals)
