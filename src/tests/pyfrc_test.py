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

        def step_cycle(periodic_fn) -> None:
            Logger.periodic_before_user()
            periodic_fn()
            bot.robot_periodic()
            bot.simulation_periodic()
            Logger.periodic_after_user(1000, 100)

        # Select Fallback Drive Forward and verify enabled auto -> teleop cancel stops drive
        bot.container.chooser.set_default("Fallback Drive Forward")
        DriverStationSim.set_enabled(False)
        DriverStationSim.notify_new_data()
        bot.disabled_start()
        step_cycle(bot.disabled_periodic)

        DriverStationSim.set_robot_mode(hal.RobotMode.AUTONOMOUS)
        DriverStationSim.set_enabled(True)
        DriverStationSim.notify_new_data()
        bot.autonomous_start()
        assert bot.autonomous_command is not None
        assert bot.autonomous_command.get_name() == "Fallback Drive Forward"
        assert CommandScheduler.get_instance().is_scheduled(bot.autonomous_command)
        step_cycle(bot.autonomous_periodic)
        assert any(
            abs(s.velocity) > 0.1 for s in bot.container.drive.expected_swerve_states
        )

        DriverStationSim.set_robot_mode(hal.RobotMode.TELEOPERATED)
        DriverStationSim.notify_new_data()
        bot.teleop_start()
        assert not CommandScheduler.get_instance().is_scheduled(bot.autonomous_command)
        assert all(
            abs(s.velocity) < 1e-6 for s in bot.container.drive.expected_swerve_states
        )
        step_cycle(bot.teleop_periodic)

        DriverStationSim.set_robot_mode(hal.RobotMode.UTILITY)
        DriverStationSim.notify_new_data()
        bot.utility_start()
        step_cycle(bot.utility_periodic)
    finally:
        DriverStationSim.set_enabled(False)
        DriverStationSim.notify_new_data()
        Logger.end()
        Logger.reset()

    assert RobotController.get_time is orig_get_time
