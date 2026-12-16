from pykit.networktables.loggednetworkboolean import LoggedNetworkBoolean
from wpiutil import Alert

from util.alertutil import get_or_create_alert


class PreflightChecklist:
    class PreflightCheck:
        def __init__(self, name: str, key: str, expected: bool) -> None:
            self._key = key
            self._name = name
            self._value = LoggedNetworkBoolean(key, not expected)
            self._expected = expected
            self.alert = get_or_create_alert(
                "preflight", key, "Check Failed: " + name, Alert.Level.HIGH
            )

        def update(self) -> None:
            """
            Sets the proper alert for this check based on the value, which should be set by the
            user to indicate whether the check has been completed or not
            """
            self.alert.set(not self.value())

        def value(self) -> bool:
            """
            Returns the value of this check, which should be set by the user to indicate whether
            the check has been completed or not
            """
            return self._value.get() == self._expected

        @property
        def name(self) -> str:
            return self._name

    def __init__(self) -> None:
        self.checks: list[PreflightChecklist.PreflightCheck] = [
            PreflightChecklist.PreflightCheck(
                "DriverStation restarted?", "Preflight/DSR", True
            ),
            PreflightChecklist.PreflightCheck(
                "Robot has Power", "Preflight/RobotPower", True
            ),
            PreflightChecklist.PreflightCheck(
                "Robot was powered on in starting config", "Preflight/RobotStart", True
            ),
            PreflightChecklist.PreflightCheck(
                "Lens cap is removed?", "Preflight/LensCap", True
            ),
            PreflightChecklist.PreflightCheck(
                "E-Stop is Disengaged", "Preflight/E-Stop", True
            ),
            PreflightChecklist.PreflightCheck(
                "Xbox is Connected", "Preflight/Xbox", True
            ),
            PreflightChecklist.PreflightCheck(
                "Autonomous is Selected", "Preflight/Autonomous", True
            ),
            PreflightChecklist.PreflightCheck(
                "Robot in correct autonomous position", "Preflight/AutoLoc", True
            ),
            PreflightChecklist.PreflightCheck(
                "Vision returns Results", "Preflight/Vision", True
            ),
        ]

    def update(self) -> None:
        for check in reversed(self.checks):
            check.update()

    def is_complete(self) -> bool:
        return all(check.value() for check in self.checks)

    def missing(self) -> list[str]:
        return [check.name for check in self.checks if not check.value()]
