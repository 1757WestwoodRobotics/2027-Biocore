from collections.abc import Callable
from pykit.networktables.loggednetworknumber import LoggedNetworkNumber

from constants import TUNING_MODE


class LoggedTunableNumber:
    """A dashboard-tunable number backed by `/Tuning/<key>` when `TUNING_MODE` is enabled."""

    _table_key: str = "/Tuning"
    _last_has_changed_values: dict[str, float] = {}
    _tunable_numbers: list["LoggedTunableNumber"] = []

    def __init__(self, key: str, default: float = 0.0) -> None:
        self._key = f"{LoggedTunableNumber._table_key}/{key}"
        self._default = default
        self._callbacks: list[Callable[[float], None]] = []
        self._dashboard_number: LoggedNetworkNumber | None = (
            LoggedNetworkNumber(self._key, default) if TUNING_MODE else None
        )
        LoggedTunableNumber._tunable_numbers.append(self)

    def get(self) -> float:
        """Return the tuned value in `TUNING_MODE`, or the default value."""
        if TUNING_MODE and self._dashboard_number is not None:
            return self._dashboard_number.get()
        return self._default

    def has_changed(self) -> bool:
        """Return True if the value changed since the previous check."""
        current_value = self.get()
        if self._key not in self._last_has_changed_values:
            self._last_has_changed_values[self._key] = current_value
            return TUNING_MODE
        if self._last_has_changed_values[self._key] != current_value:
            self._last_has_changed_values[self._key] = current_value
            return True
        return False

    @staticmethod
    def if_changed(
        func: Callable[[list[float]], None],
        tunable_numbers: list["LoggedTunableNumber"],
    ) -> None:
        """Invoke `func` with current values if any tunable number changed."""
        if any(num.has_changed() for num in tunable_numbers):
            func([num.get() for num in tunable_numbers])

    def on_change(self, func: Callable[[float], None]) -> None:
        """Register a callback invoked when the value changes."""
        self._callbacks.append(func)

    def periodic(self) -> None:
        """Invoke registered callbacks if the value changed."""
        if self.has_changed():
            current_value = self.get()
            for callback in self._callbacks:
                callback(current_value)

    @staticmethod
    def update_all() -> None:
        """Check all tunable numbers and fire change callbacks."""
        if TUNING_MODE:
            for tunable_number in LoggedTunableNumber._tunable_numbers:
                tunable_number.periodic()


class AutoUpdateGroup:
    """Group of `LoggedTunableNumber`s firing a shared callback on any change."""

    _update_groups: list["AutoUpdateGroup"] = []

    def __init__(
        self,
        callback: Callable[..., None],
        tunable_numbers: list[LoggedTunableNumber],
    ) -> None:
        self._callback = callback
        self._tunable_numbers = tunable_numbers
        self._last_values = [num.get() for num in tunable_numbers]
        AutoUpdateGroup._update_groups.append(self)

    def periodic(self) -> None:
        """Invoke callback if any tunable number changed."""
        current_values = [num.get() for num in self._tunable_numbers]
        if current_values != self._last_values:
            self._last_values = current_values
            self._callback(*current_values)

    @staticmethod
    def update_all() -> None:
        """Update all registered groups."""
        if TUNING_MODE:
            for update_group in AutoUpdateGroup._update_groups:
                update_group.periodic()
