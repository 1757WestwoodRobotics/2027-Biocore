"""Curvature drive (Chezy drive) maintaining constant curvature for a rotation input."""

from collections.abc import Callable

from commands2 import Command

from subsystems.drive.drivesubsystem import DriveSubsystem


class CurvatureDrive(Command):
    """Robot-relative curvature drive."""

    def __init__(
        self,
        drive: DriveSubsystem,
        forward: Callable[[], float],
        rotation: Callable[[], float],
    ) -> None:
        super().__init__()
        self.drive = drive
        self.forward = forward
        self.rotation = rotation
        self.add_requirements(self.drive)
        self.set_name(type(self).__name__)

    def execute(self) -> None:
        self.drive.arcade_drive_with_factors(
            self.forward(),
            0.0,
            self.rotation() * abs(self.forward()),
            DriveSubsystem.CoordinateMode.RobotRelative,
        )
