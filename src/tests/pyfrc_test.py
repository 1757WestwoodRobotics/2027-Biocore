# pylint: disable=no-member
import hal
from commands2.commandscheduler import CommandScheduler
from pykit.logger import Logger
from wpilib import RobotController
from wpilib.simulation import DriverStationSim

from preflight import PreflightChecklist
from simulation import SimulationManager
from subsystems.drive.driveio import DriveIO
from subsystems.drive.drivesubsystem import DriveSubsystem
from subsystems.drive.swervemoduleio import SwerveModuleIO


def test_simulation_manager_inactive_for_base_io() -> None:
    drive = DriveSubsystem(
        DriveIO(),
        (
            SwerveModuleIO("fl"),
            SwerveModuleIO("fr"),
            SwerveModuleIO("bl"),
            SwerveModuleIO("br"),
        ),
    )
    sim = SimulationManager(drive)
    assert sim.active is False
    sim.update(0.02)


def test_preflight_checklist_reinstantiation_safe() -> None:
    first = PreflightChecklist()
    second = PreflightChecklist()
    assert len(first.checks) == len(second.checks)


def test_orion_simulation_lifecycle(tmp_path, monkeypatch) -> None:
    monkeypatch.chdir(tmp_path)
    hal.initialize()
    Logger.reset()
    CommandScheduler.get_instance().reset_instance()

    from robot import Orion  # pylint: disable=import-outside-toplevel

    orig_get_time = RobotController.get_time
    try:
        bot = Orion()
        bot.simulation_start()
        assert bot.sim_manager is not None
        assert bot.sim_manager.active is True

        # Select Fallback Drive Forward and verify enabled auto -> teleop cancel stops drive
        bot.container.chooser.set_default("Fallback Drive Forward")
        DriverStationSim.set_enabled(False)
        DriverStationSim.notify_new_data()
        bot.robot_periodic()
        bot.simulation_periodic()
        bot.disabled_start()
        bot.disabled_periodic()

        DriverStationSim.set_robot_mode(hal.RobotMode.AUTONOMOUS)
        DriverStationSim.set_enabled(True)
        DriverStationSim.notify_new_data()
        bot.autonomous_start()
        assert bot.autonomousCommand is not None
        assert bot.autonomousCommand.get_name() == "Fallback Drive Forward"
        assert CommandScheduler.get_instance().is_scheduled(bot.autonomousCommand)
        bot.autonomous_periodic()
        bot.robot_periodic()
        bot.simulation_periodic()
        assert any(
            abs(s.velocity) > 0.1 for s in bot.container.drive.expectedSwerveStates
        )

        DriverStationSim.set_robot_mode(hal.RobotMode.TELEOPERATED)
        DriverStationSim.notify_new_data()
        bot.teleop_start()
        assert not CommandScheduler.get_instance().is_scheduled(bot.autonomousCommand)
        assert all(
            abs(s.velocity) < 1e-6 for s in bot.container.drive.expectedSwerveStates
        )
        bot.teleop_periodic()
        bot.robot_periodic()
        bot.simulation_periodic()

        DriverStationSim.set_robot_mode(hal.RobotMode.UTILITY)
        DriverStationSim.notify_new_data()
        bot.utility_start()
        bot.utility_periodic()
    finally:
        DriverStationSim.set_enabled(False)
        DriverStationSim.notify_new_data()
        Logger.end()
        Logger.reset()

    assert RobotController.get_time is orig_get_time
