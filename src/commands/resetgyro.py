from commands2 import Command

from robotstate import RobotState
from subsystems.drive.drivesubsystem import DriveSubsystem


class ResetGyro(Command):
    """Zero the robot heading while preserving position."""

    def __init__(self, drive: DriveSubsystem) -> None:
        super().__init__()
        self.set_name(type(self).__name__)
        self.drive = drive
        self.add_requirements(self.drive)

    def initialize(self) -> None:
        print(f"Command: {self.get_name()}")

    def execute(self) -> None:
        RobotState.reset_gyro()

    def end(self, _interrupted: bool) -> None:
        print("... DONE")

    def is_finished(self) -> bool:
        return True
