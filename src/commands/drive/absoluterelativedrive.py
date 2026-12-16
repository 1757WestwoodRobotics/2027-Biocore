from collections.abc import Callable
from math import atan2, pi

from commands2 import Command
from wpilib import Alliance, MatchState
from wpimath import PIDController, Rotation2d

from constants.trajectory import ROTATION_D_GAIN, ROTATION_I_GAIN, ROTATION_P_GAIN
from robotstate import RobotState
from subsystems.drive.drivesubsystem import DriveSubsystem
from util.angleoptimize import optimize_angle


class AbsoluteRelativeDrive(Command):
    """Field-relative translation with absolute heading-stick rotation control."""

    # pylint:disable-next=too-many-arguments, too-many-positional-arguments
    def __init__(
        self,
        drive: DriveSubsystem,
        forward: Callable[[], float],
        sideways: Callable[[], float],
        rotation_x: Callable[[], float],
        rotation_y: Callable[[], float],
    ) -> None:
        super().__init__()
        self.drive = drive
        self.forward = forward
        self.sideways = sideways
        self.rotation_pid = PIDController(
            ROTATION_P_GAIN, ROTATION_I_GAIN, ROTATION_D_GAIN
        )
        self.rotation_y = rotation_y
        self.rotation_x = rotation_x
        self.add_requirements(self.drive)
        self.set_name(type(self).__name__)

    def rotation(self) -> float:
        rx, ry = self.rotation_x(), self.rotation_y()
        if rx == 0 and ry == 0:
            return 0.0

        target_rotation = atan2(rx, ry)
        if MatchState.get_alliance() == Alliance.RED:
            target_rotation += pi

        optimized_direction = optimize_angle(
            RobotState.get_rotation(), Rotation2d(target_rotation)
        ).radians()
        return self.rotation_pid.calculate(
            RobotState.get_rotation().radians(), optimized_direction
        )

    def execute(self) -> None:
        rotation = self.rotation()
        vx, vy = self.forward(), self.sideways()
        if abs(vx) < 0.01 and abs(vy) < 0.01 and abs(rotation) < 0.01:
            self.drive.defense_state()
            return

        sign = -1.0 if MatchState.get_alliance() == Alliance.RED else 1.0
        self.drive.arcade_drive_with_factors(
            sign * vx,
            sign * vy,
            rotation,
            DriveSubsystem.CoordinateMode.FieldRelative,
        )
