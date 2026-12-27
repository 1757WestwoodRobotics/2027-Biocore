#!/usr/bin/env python3

import os
import time

import commands2
from commands2.commandscheduler import CommandScheduler
from phoenix6.signal_logger import SignalLogger
import phoenix6.unmanaged
from pykit.logfileutil import LogFileUtil
from pykit.loggedopmoderobot import LoggedOpModeRobot
from pykit.logger import Logger
from pykit.networktables.nt4publisher import NT4Publisher
from pykit.wpilog.usbdriveutil import USBDriveUtil
from pykit.wpilog.wpilogreader import WPILOGReader
from pykit.wpilog.wpilogwriter import WPILOGWriter
import wpilib

try:
    from pathplannerlib.commands import PathPlannerLogging
except ImportError:
    PathPlannerLogging = None

from constants import ROBOT_MODE, RobotMode
from opmodes.auto import register_pathplanner_autos
from robotcontainer import RobotContainer
from simulation import SimulationManager
from util import elasticlib, phoenixutil


class Orion(LoggedOpModeRobot):
    """OpMode-based robot class, launched via `wpilib.RobotBase.main(Orion)`."""

    def __init__(self) -> None:
        super().__init__()
        self.selected_opmode: wpilib.OpMode | None = None
        phoenix6.unmanaged.set_phoenix_diagnostics_start_time(-1)
        Logger.record_metadata("Robot", type(self).__name__)

        match ROBOT_MODE:
            case RobotMode.REAL:
                Logger.record_deploy_metadata()
                Logger.add_data_receiver(NT4Publisher(True))
                if USBDriveUtil.is_usb_mounted("/U"):
                    Logger.add_data_receiver(WPILOGWriter())
                else:
                    fallback_dir = "/home/lvuser/pyLogs"
                    os.makedirs(fallback_dir, exist_ok=True)
                    Logger.add_data_receiver(
                        WPILOGWriter(filename=None, path=fallback_dir)
                    )
            case RobotMode.SIMULATION:
                Logger.add_data_receiver(WPILOGWriter())
                Logger.add_data_receiver(NT4Publisher(True))
            case RobotMode.REPLAY:
                self.set_use_timing(False)
                log_path = os.path.abspath(os.environ["LOG_PATH"])
                print(f"Starting log from {log_path}")
                Logger.set_replay_source(WPILOGReader(log_path))
                Logger.add_data_receiver(
                    WPILOGWriter(LogFileUtil.add_path_suffix(log_path, "_sim"))
                )
        Logger.start()

        boot_start = time.monotonic()
        self.container = RobotContainer()
        print(
            f"[Boot] RobotContainer initialized in {time.monotonic() - boot_start:.1f}s"
        )

        self._init_scheduler()
        self._init_opmodes()
        self.sim_manager: SimulationManager | None = None

    def _init_opmodes(self) -> None:
        register_pathplanner_autos(self)
        self.publish_opmodes()

        def on_select(_name: str, opmode: wpilib.OpMode) -> None:
            self.selected_opmode = opmode
            self.container.auto_selected = bool(
                getattr(opmode, "counts_as_auto", False)
            )

        def on_close(_name: str, opmode: wpilib.OpMode) -> None:
            if self.selected_opmode is opmode:
                self.selected_opmode = None
                self.container.auto_selected = False

        self.add_opmode_select_listener(on_select)
        self.add_opmode_close_listener(on_close)

    def _init_scheduler(self) -> None:
        SignalLogger.enable_auto_logging(False)
        scheduler = CommandScheduler.get_instance()
        scheduler.set_period(1)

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
        periodic_start = wpilib.RobotController.get_monotonic_time()
        phoenixutil.update_signals()
        phoenix_update = wpilib.RobotController.get_monotonic_time()
        self.container.robot_periodic()
        robot_periodic = wpilib.RobotController.get_monotonic_time()
        CommandScheduler.get_instance().run()
        scheduler_update = wpilib.RobotController.get_monotonic_time()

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

    def simulation_start(self) -> None:
        self.sim_manager = SimulationManager(self.container.drive)

    def simulation_periodic(self) -> None:
        if self.sim_manager is not None:
            self.sim_manager.update(self.get_period())


if __name__ == "__main__":
    wpilib.RobotBase.main(Orion)
