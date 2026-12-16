from math import atan2, pi
import typing
from commands2 import Command
from wpilib import Alliance, MatchState
from wpimath import PIDController, Rotation2d
from robotstate import RobotState
from subsystems.drive.drivesubsystem import DriveSubsystem
from util.angleoptimize import optimize_angle

from constants.trajectory import kRotationPGain, kRotationIGain, kRotationDGain


class AbsoluteRelativeDrive(Command):
    # pylint:disable-next=too-many-arguments, too-many-positional-arguments
    def __init__(
        self,
        drive: DriveSubsystem,
        forward: typing.Callable[[], float],
        sideways: typing.Callable[[], float],
        rotation_x: typing.Callable[[], float],
        rotation_y: typing.Callable[[], float],
    ) -> None:
        Command.__init__(self)

        self.drive = drive
        self.forward = forward
        self.sideways = sideways
        self.rotationPid = PIDController(kRotationPGain, kRotationIGain, kRotationDGain)
        self.rotationY = rotation_y
        self.rotationX = rotation_x

        self.add_requirements(self.drive)
        self.set_name(type(self).__name__)

    def rotation(self) -> float:
        target_rotation = atan2(
            self.rotationX(), self.rotationY()
        )  # rotate to be relative to driver
        if self.rotationX() == 0 and self.rotationY() == 0:
            return 0

        if MatchState.get_alliance() == Alliance.RED:
            target_rotation += pi

        optimized_direction = optimize_angle(
            RobotState.get_rotation(), Rotation2d(target_rotation)
        ).radians()
        return self.rotationPid.calculate(
            RobotState.get_rotation().radians(), optimized_direction
        )

    def execute(self) -> None:
        rotation = self.rotation()
        if (
            abs(self.forward()) < 0.01
            and abs(self.sideways()) < 0.01
            and abs(rotation) < 0.01
        ):  # deadband should put to zero, put a delta errorbound for floats
            self.drive.defense_state()
        else:
            if MatchState.get_alliance() == Alliance.RED:
                # if we're on the other side, switch the controls around
                self.drive.arcade_drive_with_factors(
                    -self.forward(),
                    -self.sideways(),
                    rotation,
                    DriveSubsystem.CoordinateMode.FieldRelative,
                )
            else:
                self.drive.arcade_drive_with_factors(
                    self.forward(),
                    self.sideways(),
                    rotation,
                    DriveSubsystem.CoordinateMode.FieldRelative,
                )
