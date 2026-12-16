from enum import Enum, auto
import math

from commands2 import Command
from wpimath import Pose2d, Transform2d

from constants.auto import AUTO_DISTANCE_THRESHOLD
from robotstate import RobotState
from subsystems.drive.drivesubsystem import DriveSubsystem


class DriveDistance(Command):
    """Drive open-loop along robot X or Y until reaching target distance."""

    class Axis(Enum):
        X = auto()
        Y = auto()

    def __init__(
        self, distance: float, speed_factor: float, axis: Axis, drive: DriveSubsystem
    ) -> None:
        super().__init__()
        self.set_name(type(self).__name__)
        self.distance = math.copysign(distance, distance * speed_factor)
        self.speed_factor = math.copysign(speed_factor, distance * speed_factor)
        self.axis = axis
        self.drive = drive
        self.add_requirements(self.drive)
        self.target_pose: Pose2d | None = None
        self.distance_to_target: float | None = None

    def initialize(self) -> None:
        current_pose = RobotState.get_field_pose()
        delta = (
            Transform2d(self.distance, 0, 0)
            if self.axis is DriveDistance.Axis.X
            else Transform2d(0, self.distance, 0)
        )
        self.target_pose = current_pose + delta
        self.update_distance_to_target()

    def execute(self) -> None:
        self.update_distance_to_target()
        vx, vy = (
            (self.speed_factor, 0.0)
            if self.axis is DriveDistance.Axis.X
            else (0.0, self.speed_factor)
        )
        self.drive.arcade_drive_with_factors(
            vx, vy, 0.0, DriveSubsystem.CoordinateMode.RobotRelative
        )

    def end(self, _interrupted: bool) -> None:
        self.drive.arcade_drive_with_factors(
            0.0, 0.0, 0.0, DriveSubsystem.CoordinateMode.RobotRelative
        )

    def is_finished(self) -> bool:
        if self.distance_to_target is None:
            return False
        return self.distance_to_target < AUTO_DISTANCE_THRESHOLD

    def update_distance_to_target(self) -> None:
        if self.target_pose is None:
            return
        current_pose = RobotState.get_field_pose()
        self.distance_to_target = current_pose.translation().distance(
            self.target_pose.translation()
        )
