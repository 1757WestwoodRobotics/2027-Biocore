from functools import partial
import os
from typing import TYPE_CHECKING

import commands2
import commands2.cmd as Commands
import hal
import wpilib
from wpilib.opmodes import autonomous

try:
    from pathplannerlib.auto import PathPlannerAuto
except ImportError:
    PathPlannerAuto = None

from constants.field import AUTO_DURATION
from opmodes.command_opmode import CommandOpMode
from subsystems.drive.drivesubsystem import DriveSubsystem
from util import fliputil

if TYPE_CHECKING:
    from robot import Orion


@autonomous(
    name="Do Nothing",
    group="Autonomous",
    description="Waits for the duration of autonomous without driving.",
)
class DoNothingOpMode(CommandOpMode):
    """No-op autonomous OpMode that keeps the robot idle."""

    counts_as_auto = False

    def __init__(self, _robot: "Orion") -> None:
        super().__init__(commands2.WaitCommand(AUTO_DURATION))


@autonomous(
    name="Fallback Drive Forward",
    group="Autonomous",
    description="Drives robot-relative forward at 25% for 2 seconds.",
)
class FallbackDriveForwardOpMode(CommandOpMode):
    """Simple open-loop drive-forward autonomous OpMode."""

    def __init__(self, robot: "Orion") -> None:
        drive = robot.container.drive
        command = (
            Commands.run(
                lambda: drive.arcade_drive_with_factors(
                    0.25,
                    0.0,
                    0.0,
                    DriveSubsystem.CoordinateMode.ROBOT_RELATIVE,
                ),
                drive,
            )
            .with_timeout(2.0)
            .finally_do(
                lambda _interrupted: drive.arcade_drive_with_factors(
                    0.0,
                    0.0,
                    0.0,
                    DriveSubsystem.CoordinateMode.ROBOT_RELATIVE,
                )
            )
            .with_name("Fallback Drive Forward")
        )
        super().__init__(command)


def _make_pathplanner_opmode(auto_name: str) -> CommandOpMode:
    assert PathPlannerAuto is not None
    auto_command = PathPlannerAuto(auto_name)
    raw_starting_pose = getattr(auto_command, "_startingPose", None)
    starting_pose = (
        fliputil.field_pose(raw_starting_pose)
        if raw_starting_pose is not None
        else None
    )
    return CommandOpMode(auto_command, starting_pose=starting_pose)


def register_pathplanner_autos(robot: "Orion") -> None:
    """Register every deployed `.auto` routine as its own autonomous `OpMode`."""
    if PathPlannerAuto is None:
        return
    autos_dir = os.path.join(wpilib.get_deploy_directory(), "pathplanner", "autos")
    if not os.path.isdir(autos_dir):
        return
    for filename in sorted(os.listdir(autos_dir)):
        name, ext = os.path.splitext(filename)
        if ext.lower() != ".auto":
            continue
        robot.add_opmode_factory(
            hal.RobotMode.AUTONOMOUS,  # pylint: disable=no-member
            name,
            "PathPlanner",
            f"PathPlanner autonomous routine: {name}",
            partial(_make_pathplanner_opmode, name),
        )
