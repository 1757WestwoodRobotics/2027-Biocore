#!/usr/bin/env python3

import os
import time
import typing

import commands2
from commands2.commandscheduler import CommandScheduler
from phoenix6.signal_logger import SignalLogger
import phoenix6.unmanaged
from pykit.loggedrobot import LoggedRobot
from pykit.logger import Logger
from pykit.networktables.loggednetworkstring import LoggedNetworkString
from pykit.networktables.nt4publisher import NT4Publisher
from pykit.wpilog.wpilogreader import WPILOGReader
from pykit.wpilog.wpilogwriter import WPILOGWriter
import wpilib

try:
    from pathplannerlib.commands import PathPlannerLogging
except ImportError:
    PathPlannerLogging = None

import constants
from robotcontainer import RobotContainer
from simulation import SimulationManager
from util import elasticlib
from util.phoenixutil import PhoenixUtil


class Orion(LoggedRobot):
    """
    Default robot class, launched via `wpilib.RobotBase.main(Orion)`.
    """

    autonomousCommand: typing.Optional[commands2.Command] = None
    enablePurpose: LoggedNetworkString = LoggedNetworkString("Enable Purpose", "")

    def __init__(self) -> None:
        super().__init__()
        phoenix6.unmanaged.set_phoenix_diagnostics_start_time(
            -1
        )  # disable diagnostic server, before anything happens
        Logger.record_metadata("Robot", type(self).__name__)
        match constants.kRobotMode:
            case constants.RobotModes.REAL:
                deploy_config = wpilib.deployinfo.get_deploy_data()
                if deploy_config is not None:
                    Logger.record_metadata(
                        "Deploy Host", deploy_config.get("deploy-host", "")
                    )
                    Logger.record_metadata(
                        "Deploy User", deploy_config.get("deploy-user", "")
                    )
                    Logger.record_metadata(
                        "Deploy Date", deploy_config.get("deploy-date", "")
                    )
                    Logger.record_metadata(
                        "Code Path", deploy_config.get("code-path", "")
                    )
                    Logger.record_metadata(
                        "Git Hash", deploy_config.get("git-hash", "")
                    )
                    Logger.record_metadata(
                        "Git Branch", deploy_config.get("git-branch", "")
                    )
                    Logger.record_metadata(
                        "Git Description", deploy_config.get("git-desc", "")
                    )
                Logger.add_data_receiver(NT4Publisher(True))
                usb_mount = "/U"
                usb_logs = os.path.join(usb_mount, "logs")
                if os.path.ismount(usb_mount) or os.path.exists(usb_mount):
                    os.makedirs(usb_logs, exist_ok=True)
                    Logger.add_data_receiver(WPILOGWriter())
                else:
                    fallback_dir = "/home/lvuser/pyLogs"
                    os.makedirs(fallback_dir, exist_ok=True)
                    Logger.add_data_receiver(
                        WPILOGWriter(filename=None, path=fallback_dir)
                    )
            case constants.RobotModes.SIMULATION:
                Logger.add_data_receiver(WPILOGWriter())
                Logger.add_data_receiver(NT4Publisher(True))
            case constants.RobotModes.REPLAY:
                self.set_use_timing(
                    False
                )  # Disable timing in replay mode, run as fast as possible
                log_path = os.path.abspath(os.environ["LOG_PATH"])
                print(f"Starting log from {log_path}")
                Logger.set_replay_source(WPILOGReader(log_path))
                Logger.add_data_receiver(WPILOGWriter(log_path[:-7] + "_sim.wpilog"))
        Logger.start()

        boot_start = time.monotonic()
        self.container = RobotContainer()
        boot_elapsed = time.monotonic() - boot_start
        print(f"[Boot] RobotContainer initialized in {boot_elapsed:.1f}s")

        self._init_scheduler()
        self.sim_manager: typing.Optional[SimulationManager] = None

    def _init_scheduler(self) -> None:
        SignalLogger.enable_auto_logging(False)
        scheduler = CommandScheduler.get_instance()
        scheduler.set_period(1)  # 1s period for command scheduler watchdog

        command_count: dict[str, int] = {}

        def log_command_function(command: commands2.Command, active: bool) -> None:
            name = command.get_name()
            count = command_count.get(name, 0) + (1 if active else -1)
            command_count[name] = count
            Logger.record_output(f"Commands/{name}", count > 0)

        scheduler.on_command_initialize(lambda c: log_command_function(c, True))
        scheduler.on_command_finish(lambda c: log_command_function(c, False))
        scheduler.on_command_interrupt(lambda c: log_command_function(c, False))

        if PathPlannerLogging is not None:
            PathPlannerLogging.setLogCurrentPoseCallback(
                lambda pose: Logger.record_output("PathPlanner/CurrentPose", pose)
            )
            PathPlannerLogging.setLogTargetPoseCallback(
                lambda pose: Logger.record_output("PathPlanner/TargetPose", pose)
            )
            PathPlannerLogging.setLogActivePathCallback(
                lambda poses: Logger.record_output("PathPlanner/CurrentPath", poses)
            )

        elasticlib.select_tab("PREFLIGHT")

    def robot_periodic(self) -> None:
        periodic_start = wpilib.RobotController.get_time()
        PhoenixUtil.update_signals()
        phoenix_update = wpilib.RobotController.get_time()
        self.container.robot_periodic()
        robot_periodic = wpilib.RobotController.get_time()
        CommandScheduler.get_instance().run()
        scheduler_update = wpilib.RobotController.get_time()
        Logger.record_output(
            "Timing/RobotPeriodic/PhoenixUpdateMS",
            (phoenix_update - periodic_start) / 1_000_000.0,
        )
        Logger.record_output(
            "Timing/RobotPeriodic/ContainerUpdateMS",
            (robot_periodic - phoenix_update) / 1_000_000.0,
        )
        Logger.record_output(
            "Timing/RobotPeriodic/SchedulerUpdateMS",
            (scheduler_update - robot_periodic) / 1_000_000.0,
        )
        Logger.record_output(
            "Timing/RobotPeriodic/TotalMS",
            (scheduler_update - periodic_start) / 1_000_000.0,
        )

    def disabled_start(self) -> None:
        """Called once each time the robot enters Disabled mode."""

    def disabled_periodic(self) -> None:
        """Called periodically when disabled."""
        self.container.disabled_periodic()

    def autonomous_start(self) -> None:
        """Schedules the autonomous command selected by RobotContainer."""
        self.autonomousCommand = self.container.get_autonomous_command()
        if self.autonomousCommand is not None:
            CommandScheduler.get_instance().schedule(self.autonomousCommand)
        elasticlib.select_tab("Autonomous")

    def autonomous_periodic(self) -> None:
        """Called periodically during autonomous."""

    def teleop_start(self) -> None:
        """Cancels autonomous command when teleop starts."""
        if self.autonomousCommand is not None:
            self.autonomousCommand.cancel()
        elasticlib.select_tab("Teleoperated")

    def teleop_periodic(self) -> None:
        """Called periodically in teleop."""

    def utility_start(self) -> None:
        """Cancels all running commands at the start of utility/test mode."""
        CommandScheduler.get_instance().cancel_all()

    def utility_periodic(self) -> None:
        """Called periodically in utility/test mode."""

    def simulation_start(self) -> None:
        self.sim_manager = SimulationManager(self.container.drive)

    def simulation_periodic(self) -> None:
        if self.sim_manager is not None:
            self.sim_manager.update(self.get_period())


if __name__ == "__main__":
    wpilib.RobotBase.main(Orion)
