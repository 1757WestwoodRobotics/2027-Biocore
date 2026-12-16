import typing
from commands2 import Command
from wpilib import Alliance, MatchState
from wpimath import PIDController, Rotation2d

from robotstate import RobotState
from subsystems.drive.drivesubsystem import DriveSubsystem
from util.angleoptimize import optimize_angle

from constants.trajectory import kRotationPGain, kRotationIGain, kRotationDGain


class AngleAlignDrive(Command):
    def __init__(
        self,
        drive: DriveSubsystem,
        forward: typing.Callable[[], float],
        sideways: typing.Callable[[], float],
    ) -> None:
        Command.__init__(self)

        self.drive = drive
        self.forward = forward
        self.sideways = sideways
        self.rotationPid = PIDController(kRotationPGain, kRotationIGain, kRotationDGain)
        self.targetRotation = Rotation2d()
        self.add_requirements(self.drive)
        self.set_name(type(self).__name__)

    def initialize(self) -> None:
        current_rotation = RobotState.get_rotation()
        self.targetRotation = Rotation2d.from_degrees(
            round(current_rotation.degrees() / 60) * 60
        )

    def rotation(self) -> float:
        optimized_direction = optimize_angle(
            RobotState.get_rotation(), self.targetRotation
        ).radians()
        return self.rotationPid.calculate(
            RobotState.get_rotation().radians(), optimized_direction
        )

    def execute(self) -> None:
        if MatchState.get_alliance() == Alliance.RED:
            self.drive.arcade_drive_with_factors(
                -self.forward(),
                -self.sideways(),
                self.rotation(),
                DriveSubsystem.CoordinateMode.FieldRelative,
            )
        else:
            self.drive.arcade_drive_with_factors(
                self.forward(),
                self.sideways(),
                self.rotation(),
                DriveSubsystem.CoordinateMode.FieldRelative,
            )
