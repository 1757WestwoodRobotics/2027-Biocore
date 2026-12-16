import typing
from commands2 import Command
from wpilib import Alliance, MatchState, Preferences

from subsystems.drive.drivesubsystem import DriveSubsystem


class FieldRelativeDrive(Command):
    def __init__(
        self,
        drive: DriveSubsystem,
        forward: typing.Callable[[], float],
        sideways: typing.Callable[[], float],
        rotation: typing.Callable[[], float],
    ) -> None:
        Command.__init__(self)

        self.drive = drive
        self.forward = forward
        self.sideways = sideways
        self.rotation = rotation

        self.add_requirements(self.drive)
        self.set_name(type(self).__name__)
        Preferences.init_float("Robot Relative Sensitivity", 0.4)

    def execute(self) -> None:
        if MatchState.get_alliance() == Alliance.RED:
            self.drive.arcade_drive_with_factors(
                -self.forward(),
                -self.sideways(),
                self.rotation()
                * Preferences.get_float(
                    "Robot Relative Sensitivity", 0.4
                ),  # better control
                DriveSubsystem.CoordinateMode.FieldRelative,
            )
        else:
            self.drive.arcade_drive_with_factors(
                self.forward(),
                self.sideways(),
                self.rotation()
                * Preferences.get_float(
                    "Robot Relative Sensitivity", 0.4
                ),  # better control
                DriveSubsystem.CoordinateMode.FieldRelative,
            )
