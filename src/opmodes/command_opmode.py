import commands2
from commands2.commandscheduler import CommandScheduler
import wpilib
from wpimath import Pose2d

from robotstate import RobotState
from util import elasticlib


class CommandOpMode(wpilib.OpMode):
    """Adapts a `commands2.Command` to WPILib 2027's `OpMode` lifecycle."""

    counts_as_auto: bool = True

    def __init__(
        self,
        command: commands2.Command,
        *,
        tab: str | None = "Autonomous",
        starting_pose: Pose2d | None = None,
    ) -> None:
        super().__init__()
        self.command = command
        self._tab = tab
        if starting_pose is not None:
            RobotState.set_autonomous_starting_location(starting_pose)

    def start(self) -> None:
        """Schedule the OpMode command when enabled."""
        CommandScheduler.get_instance().schedule(self.command)
        if self._tab is not None:
            elasticlib.select_tab(self._tab)

    def end(self) -> None:
        """Cancel the OpMode command when disabled or switched away."""
        if CommandScheduler.get_instance().is_scheduled(self.command):
            self.command.cancel()
