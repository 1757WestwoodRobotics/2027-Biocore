import math
from enum import Enum, auto
from typing import Optional

from commands2 import Command
from wpimath import Pose2d, Transform2d

from robotstate import RobotState
from subsystems.drive.drivesubsystem import DriveSubsystem

from constants.auto import kAutoDistanceThreshold


class DriveDistance(Command):
    class Axis(Enum):
        X = auto()
        Y = auto()

    def __init__(
        self, distance: float, speed_factor: float, axis: Axis, drive: DriveSubsystem
    ) -> None:
        Command.__init__(self)
        self.set_name(type(self).__name__)

        self.distance = math.copysign(distance, distance * speed_factor)
        self.speedFactor = math.copysign(speed_factor, distance * speed_factor)
        self.axis = axis
        self.drive = drive
        self.add_requirements(self.drive)
        self.targetPose: Optional[Pose2d] = None
        self.distanceToTarget: Optional[float] = None

    def initialize(self) -> None:
        current_pose = RobotState.get_field_pose()
        if self.axis is DriveDistance.Axis.X:
            self.targetPose = current_pose + Transform2d(self.distance, 0, 0)
        elif self.axis is DriveDistance.Axis.Y:
            self.targetPose = current_pose + Transform2d(0, self.distance, 0)
        self.update_distance_to_target()

    def execute(self) -> None:
        self.update_distance_to_target()
        if self.axis is DriveDistance.Axis.X:
            self.drive.arcade_drive_with_factors(
                self.speedFactor, 0, 0, DriveSubsystem.CoordinateMode.RobotRelative
            )
        elif self.axis is DriveDistance.Axis.Y:
            self.drive.arcade_drive_with_factors(
                0, self.speedFactor, 0, DriveSubsystem.CoordinateMode.RobotRelative
            )

    # pylint: disable-next=unused-argument
    def end(self, interrupted: bool) -> None:
        self.drive.arcade_drive_with_factors(
            0, 0, 0, DriveSubsystem.CoordinateMode.RobotRelative
        )

    def is_finished(self) -> bool:
        if self.distanceToTarget is None:
            return False
        return self.distanceToTarget < kAutoDistanceThreshold

    def update_distance_to_target(self) -> None:
        if self.targetPose is None:
            return
        current_pose = RobotState.get_field_pose()
        self.distanceToTarget = current_pose.translation().distance(
            self.targetPose.translation()
        )
