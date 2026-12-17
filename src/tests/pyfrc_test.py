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


def _select_and_step(bot: object, opmode_id: int, mode: object, enabled: bool) -> None:
    DriverStationSim.set_opmode(opmode_id)
    DriverStationSim.set_robot_mode(mode)  # type: ignore[arg-type]
    DriverStationSim.set_enabled(enabled)
    DriverStationSim.notify_new_data()
    Logger.periodic_before_user()
    bot._loop_func()  # type: ignore[attr-defined]  # pylint: disable=protected-access
    Logger.periodic_after_user(1000, 100)


def test_orion_simulation_lifecycle(tmp_path, monkeypatch) -> None:
    monkeypatch.chdir(tmp_path)
    hal.initialize()
    Logger.reset()
    CommandScheduler.get_instance().reset_instance()

    from opmodes.auto import (  # pylint: disable=import-outside-toplevel
        DoNothingOpMode,
        FallbackDriveForwardOpMode,
    )
    from opmodes.teleop import (  # pylint: disable=import-outside-toplevel
        TeleopOpMode,
        UtilityOpMode,
    )
    from robot import Orion  # pylint: disable=import-outside-toplevel

    orig_get_time = RobotController.get_time
    bot: Orion | None = None
    try:
        bot = Orion()
        bot.simulation_start()
        assert bot.sim_manager is not None
        assert bot.sim_manager.active is True

        options = {opt.name: opt.id for opt in DriverStationSim.get_opmode_options()}
        assert {"Do Nothing", "Fallback Drive Forward", "Teleop", "Utility"} <= set(
            options
        )

        # Selecting Do Nothing keeps the no-auto alert active
        _select_and_step(bot, options["Do Nothing"], hal.RobotMode.AUTONOMOUS, False)
        assert isinstance(bot.selected_opmode, DoNothingOpMode)
        assert bot.container.auto_selected is False

        # Select Fallback Drive Forward and verify enabled auto -> teleop cancel stops drive
        _select_and_step(
            bot, options["Fallback Drive Forward"], hal.RobotMode.AUTONOMOUS, False
        )
        assert isinstance(bot.selected_opmode, FallbackDriveForwardOpMode)
        assert bot.container.auto_selected is True
        auto_cmd = bot.selected_opmode.command

        _select_and_step(
            bot, options["Fallback Drive Forward"], hal.RobotMode.AUTONOMOUS, True
        )
        assert CommandScheduler.get_instance().is_scheduled(auto_cmd)
        assert any(
            abs(s.velocity) > 0.1 for s in bot.container.drive.expected_swerve_states
        )

        _select_and_step(bot, options["Teleop"], hal.RobotMode.TELEOPERATED, True)
        assert isinstance(bot.selected_opmode, TeleopOpMode)
        assert not CommandScheduler.get_instance().is_scheduled(auto_cmd)
        assert all(
            abs(s.velocity) < 1e-6 for s in bot.container.drive.expected_swerve_states
        )

        _select_and_step(bot, options["Utility"], hal.RobotMode.UTILITY, True)
        assert isinstance(bot.selected_opmode, UtilityOpMode)
    finally:
        DriverStationSim.set_enabled(False)
        DriverStationSim.notify_new_data()
        if bot is not None:
            bot.end_competition()
        Logger.end()
        Logger.reset()

    assert RobotController.get_time is orig_get_time
