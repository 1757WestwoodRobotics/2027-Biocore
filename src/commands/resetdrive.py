from commands2 import Command
from wpimath import Pose2d

from robotstate import RobotState
from subsystems.drive.drivesubsystem import DriveSubsystem


class ResetDrive(Command):
    """Re-seed swerve module encoders and reset robot pose."""

    def __init__(self, drive: DriveSubsystem, position: Pose2d = Pose2d()) -> None:
        super().__init__()
        self.set_name(type(self).__name__)
        self.drive = drive
        self.position = position
        self.add_requirements(self.drive)

    def initialize(self) -> None:
        print(f"Command: {self.get_name()}")

    def execute(self) -> None:
        self.drive.reset_swerve_modules()
        RobotState.reset_pose(self.position)

    def end(self, _interrupted: bool) -> None:
        print("... DONE")

    def is_finished(self) -> bool:
        return True
