import typing
from commands2 import Command
from wpilib import Preferences

from subsystems.drive.drivesubsystem import DriveSubsystem


class ArcadeDrive(Command):  # Arcade drive is just robot relative, but no sideways
    def __init__(
        self,
        drive: DriveSubsystem,
        forward: typing.Callable[[], float],
        rotation: typing.Callable[[], float],
    ) -> None:
        Command.__init__(self)

        self.drive = drive
        self.forward = forward
        self.rotation = rotation

        self.add_requirements(self.drive)
        self.set_name(type(self).__name__)
        Preferences.init_float("Robot Relative Sensitivity", 0.2)

    def execute(self) -> None:
        self.drive.arcade_drive_with_factors(
            self.forward(),
            0,
            self.rotation()
            * Preferences.get_float(
                "Robot Relative Sensitivity", 0.2
            ),  # better control
            DriveSubsystem.CoordinateMode.RobotRelative,
        )
