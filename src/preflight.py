import tunables
from wpiutil import Alert

from util.alertutil import get_or_create_alert

_DEFAULT_CHECKS: tuple[tuple[str, str, bool], ...] = (
    ("DriverStation restarted?", "Preflight/DSR", True),
    ("Robot has Power", "Preflight/RobotPower", True),
    ("Robot was powered on in starting config", "Preflight/RobotStart", True),
    ("Lens cap is removed?", "Preflight/LensCap", True),
    ("E-Stop is Disengaged", "Preflight/E-Stop", True),
    ("Xbox is Connected", "Preflight/Xbox", True),
    ("Autonomous is Selected", "Preflight/Autonomous", True),
    ("Robot in correct autonomous position", "Preflight/AutoLoc", True),
    ("Vision returns Results", "Preflight/Vision", True),
)


class PreflightCheck:
    """Single dashboard-backed preflight checklist item with an associated alert."""

    def __init__(self, name: str, key: str, expected: bool) -> None:
        self.name = name
        self._key = key
        self._value = tunables.add_boolean(
            key, not expected
        )  # Default to failed state until operator marks it
        self._expected = expected
        self.alert = get_or_create_alert(
            "preflight", key, f"Check Failed: {name}", Alert.Level.HIGH
        )

    @property
    def passed(self) -> bool:
        """Return True if the operator marked this check at its expected state."""
        return self._value.get() == self._expected

    def update(self) -> None:
        """Sync the alert state with the current check status."""
        self.alert.set(not self.passed)


class PreflightChecklist:
    """Manages the pre-match robot readiness checklist."""

    def __init__(self) -> None:
        self.checks = [PreflightCheck(*spec) for spec in _DEFAULT_CHECKS]

    def update(self) -> None:
        for check in reversed(self.checks):
            check.update()

    @property
    def is_complete(self) -> bool:
        return all(check.passed for check in self.checks)

    @property
    def missing(self) -> list[str]:
        return [check.name for check in self.checks if not check.passed]
