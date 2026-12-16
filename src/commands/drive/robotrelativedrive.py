from collections.abc import Callable

from commands2 import Command
from wpilib import Preferences

from subsystems.drive.drivesubsystem import DriveSubsystem


class RobotRelativeDrive(Command):
    """Robot-relative holonomic drive command."""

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
        Preferences.init_float("Robot Relative Sensitivity", 0.2)

    def execute(self) -> None:
        self.drive.arcade_drive_with_factors(
            self.forward(),
            self.sideways(),
            self.rotation() * Preferences.get_float("Robot Relative Sensitivity", 0.8),
            DriveSubsystem.CoordinateMode.RobotRelative,
        )
