from collections.abc import Callable
from math import pi

from commands2 import Command
import tunables
from wpilib import Alliance, MatchState
from wpimath import PIDController, Rotation2d

from constants.trajectory import ROTATION_D_GAIN, ROTATION_I_GAIN, ROTATION_P_GAIN
from robotstate import RobotState
from subsystems.drive.drivesubsystem import DriveSubsystem


class AngleAlignDrive(Command):
    """Field-relative drive snapping heading to the nearest 60-degree increment."""

    def __init__(
        self,
        drive: DriveSubsystem,
        forward: Callable[[], float],
        sideways: Callable[[], float],
    ) -> None:
        super().__init__()
        self.drive = drive
        self.forward = forward
        self.sideways = sideways
        self.rotation_pid = PIDController(
            ROTATION_P_GAIN, ROTATION_I_GAIN, ROTATION_D_GAIN
        )
        self.rotation_pid.enable_continuous_input(-pi, pi)
        tunables.publish("AngleAlignDrive/rotation_pid", self.rotation_pid)
        self.target_rotation = Rotation2d()
        self.add_requirements(self.drive)
        self.set_name(type(self).__name__)

    def initialize(self) -> None:
        current_rotation = RobotState.get_rotation()
        self.target_rotation = Rotation2d.from_degrees(
            round(current_rotation.degrees() / 60) * 60
        )

    def rotation(self) -> float:
        return self.rotation_pid.calculate(
            RobotState.get_rotation().radians(), self.target_rotation.radians()
        )

    def execute(self) -> None:
        sign = -1.0 if MatchState.get_alliance() == Alliance.RED else 1.0
        self.drive.arcade_drive_with_factors(
            sign * self.forward(),
            sign * self.sideways(),
            self.rotation(),
            DriveSubsystem.CoordinateMode.FIELD_RELATIVE,
        )
