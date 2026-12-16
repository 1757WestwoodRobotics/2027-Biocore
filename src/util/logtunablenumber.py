from typing import Callable
from pykit.networktables.loggednetworknumber import LoggedNetworkNumber

from constants import kTuningMode


class LoggedTunableNumber:
    """
    A number that can be tuned via a dashboard when in tuning mode.
    This is linked to a NetworkTables entry at /Tuning/<key>.
    See https://docs.advantagescope.org/overview/live-sources/tuning-mode/ for more information about tuning mode.
    """

    _tableKey: str = "/Tuning"
    _lastHasChangedValues: dict[str, float] = {}
    _tunableNumbers: list["LoggedTunableNumber"] = []

    _key: str
    _default: float
    _dashboardNumber: LoggedNetworkNumber

    _callbacks: list[Callable[[float], None]]

    def __init__(self, key: str, default: float = 0.0) -> None:
        self._key = LoggedTunableNumber._tableKey + "/" + key
        self._default = default
        self._callbacks = []
        if kTuningMode:
            self._dashboardNumber = LoggedNetworkNumber(self._key, default)

        LoggedTunableNumber._tunableNumbers.append(self)

    def get(self) -> float:
        """returns the current value of the tunable number, if in tuning mode, otherwise returns the default value"""
        if kTuningMode:
            assert hasattr(self, "_dashboardNumber")
            return self._dashboardNumber.get()
        return self._default

    def has_changed(self) -> bool:
        """
        returns True if the value has changed since the last time this method was called, False otherwise
        if the value has never been checked before, it will return True in tuning mode, and False otherwise
        """
        current_value = self.get()
        if self._key not in self._lastHasChangedValues:
            self._lastHasChangedValues[self._key] = current_value
            return kTuningMode
        if self._lastHasChangedValues[self._key] != current_value:
            self._lastHasChangedValues[self._key] = current_value
            return True
        return False

    @staticmethod
    def if_changed(
        func: Callable[[list[float]], None],
        tunable_numbers: "list[LoggedTunableNumber]",
    ) -> None:
        """calls a callback with the current values of tunable_numbers if any of them have changed since the last time this method was called"""
        any_changed = False
        for tunable_number in tunable_numbers:
            if tunable_number.has_changed():
                any_changed = True
                break
        if any_changed:
            func([tunable_number.get() for tunable_number in tunable_numbers])

    def on_change(self, func: Callable[[float], None]) -> None:
        """registers a callback to be called when the value changes"""
        self._callbacks.append(func)

    def periodic(self) -> None:
        """calls the registered callbacks if the value has changed"""
        if self.has_changed():
            current_value = self.get()
            for callback in self._callbacks:
                callback(current_value)

    @staticmethod
    def update_all() -> None:
        """calls periodic on all LoggedTunableNumbers to check for changes and call callbacks"""
        if kTuningMode:
            for tunable_number in LoggedTunableNumber._tunableNumbers:
                tunable_number.periodic()


class AutoUpdateGroup:
    """
    A group of LoggedTunableNumbers that will automatically call a callback when any of them change.
    """

    _callback: Callable[..., None]
    _tunableNumbers: list[LoggedTunableNumber]
    _lastValues: list[float]

    _updateGroups: list["AutoUpdateGroup"] = []

    def __init__(
        self,
        callback: Callable[..., None],
        tunable_numbers: list[LoggedTunableNumber],
    ) -> None:
        self._callback = callback
        self._tunableNumbers = tunable_numbers
        self._lastValues = [tunable_number.get() for tunable_number in tunable_numbers]

        AutoUpdateGroup._updateGroups.append(self)

    def periodic(self) -> None:
        """calls the callback if any of the tunable numbers have changed"""
        current_values = [
            tunable_number.get() for tunable_number in self._tunableNumbers
        ]
        if current_values != self._lastValues:
            self._lastValues = current_values
            self._callback(*current_values)

    @staticmethod
    def update_all() -> None:
        """calls periodic on all AutoUpdateGroups to check for changes and call callbacks"""
        if kTuningMode:
            for update_group in AutoUpdateGroup._updateGroups:
                update_group.periodic()
