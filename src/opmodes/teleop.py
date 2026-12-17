from typing import TYPE_CHECKING

from commands2.commandscheduler import CommandScheduler
import wpilib
from wpilib.opmodes import teleop, utility

from util import elasticlib

if TYPE_CHECKING:
    from robot import Orion


@teleop(
    name="Teleop",
    group="Drive",
    description="Teleoperated driving with driver controller bindings.",
)
class TeleopOpMode(wpilib.OpMode):
    """Teleoperated mode delegating driving to `DriveSubsystem`'s default command."""

    def __init__(self, _robot: "Orion") -> None:
        super().__init__()

    def start(self) -> None:
        elasticlib.select_tab("Teleoperated")


@utility(
    name="Utility",
    group="Diagnostic",
    description="Diagnostic utility mode with active commands canceled.",
)
class UtilityOpMode(wpilib.OpMode):
    """Utility/test mode clearing scheduled commands on entry."""

    def __init__(self, _robot: "Orion") -> None:
        super().__init__()

    def start(self) -> None:
        CommandScheduler.get_instance().cancel_all()
