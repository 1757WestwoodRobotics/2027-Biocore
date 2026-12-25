from collections.abc import Callable

from commands2 import Command
from wpilib import Alliance, MatchState, Preferences

from subsystems.drive.drivesubsystem import DriveSubsystem


class FieldRelativeDrive(Command):
    """Alliance-oriented field-relative teleop drive command."""

    def __init__(
        self,
        drive: DriveSubsystem,
        forward: Callable[[], float],
        sideways: Callable[[], float],
        rotation: Callable[[], float],
    ) -> None:
        super().__init__()
        self.drive = drive
        self.forward = forward
        self.sideways = sideways
        self.rotation = rotation
        self.add_requirements(self.drive)
        self.set_name(type(self).__name__)
        Preferences.init_float("Robot Relative Sensitivity", 0.4)

    def execute(self) -> None:
        sign = -1.0 if MatchState.get_alliance() == Alliance.RED else 1.0
        self.drive.arcade_drive_with_factors(
            sign * self.forward(),
            sign * self.sideways(),
            self.rotation() * Preferences.get_float("Robot Relative Sensitivity", 0.4),
            DriveSubsystem.CoordinateMode.FIELD_RELATIVE,
        )
