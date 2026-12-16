from commands2 import Command

from subsystems.drive.drivesubsystem import DriveSubsystem


class DefenseState(Command):
    def __init__(self, drive: DriveSubsystem) -> None:
        Command.__init__(self)
        self.set_name(type(self).__name__)
        self.drive = drive

        self.add_requirements(self.drive)

    def initialize(self) -> None:
        print(f"Command: {self.get_name()}")

    def execute(self) -> None:
        self.drive.defense_state()

    def is_finished(self) -> bool:
        return True

    def end(self, _interrupted: bool) -> None:
        print("... DONE")
