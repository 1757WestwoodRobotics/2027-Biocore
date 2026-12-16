import os

import commands2
import commands2.cmd as Commands
import wpilib
from wpimath import Pose2d
from wpiutil import Alert

from pykit.networktables.loggednetworkchooser import LoggedNetworkChooser

try:
    from pathplannerlib.auto import PathPlannerAuto
except ImportError:
    PathPlannerAuto = None

from commands.defensestate import DefenseState
from commands.drive.absoluterelativedrive import AbsoluteRelativeDrive
from commands.drive.anglealign import AngleAlignDrive
from commands.resetdrive import ResetDrive
from commands.resetgyro import ResetGyro
from constants import ROBOT_MODE, RobotMode
from constants.drive import SWERVE_MODULES
from constants.field import AUTO_DURATION
from constants.vision import CAMERAS
from operatorinterface import OperatorInterface
from preflight import PreflightChecklist
from robotstate import RobotState
from subsystems.drive.driveio import DriveIO
from subsystems.drive.driveiopigeon import DriveIOPigeon
from subsystems.drive.drivesubsystem import DriveSubsystem
from subsystems.drive.swervemoduleio import SwerveModuleIO
from subsystems.drive.swervemoduleiosim import SwerveModuleIOSim
from subsystems.drive.swervemoduleiotalonfx import SwerveModuleIOCTRE
from subsystems.vision.visionio import VisionSubsystemIO
from subsystems.vision.visioniolimelight import VisionSubsystemIOLimelight
from subsystems.vision.visioniosim import VisionSubsystemIOSim
from subsystems.vision.visionsubsystem import VisionSubsystem
from util import fliputil
from util.alertutil import get_or_create_alert
from util.logtunablenumber import AutoUpdateGroup, LoggedTunableNumber


class RobotContainer:
    """Declares subsystems, autonomous chooser, alerts, and controller bindings."""

    def __init__(self) -> None:
        drive_io: DriveIO
        module_ios: tuple[
            SwerveModuleIO, SwerveModuleIO, SwerveModuleIO, SwerveModuleIO
        ]
        vision_ios: list[VisionSubsystemIO]

        match ROBOT_MODE:
            case RobotMode.REAL:
                drive_io = DriveIOPigeon()
                module_ios = (
                    SwerveModuleIOCTRE(SWERVE_MODULES[0].name, SWERVE_MODULES[0]),
                    SwerveModuleIOCTRE(SWERVE_MODULES[1].name, SWERVE_MODULES[1]),
                    SwerveModuleIOCTRE(SWERVE_MODULES[2].name, SWERVE_MODULES[2]),
                    SwerveModuleIOCTRE(SWERVE_MODULES[3].name, SWERVE_MODULES[3]),
                )
                vision_ios = [
                    VisionSubsystemIOLimelight(
                        cam.name, cam.transform, RobotState.get_rotation
                    )
                    for cam in CAMERAS
                ]
            case RobotMode.SIMULATION:
                drive_io = DriveIO()
                module_ios = (
                    SwerveModuleIOSim(SWERVE_MODULES[0].name, SWERVE_MODULES[0]),
                    SwerveModuleIOSim(SWERVE_MODULES[1].name, SWERVE_MODULES[1]),
                    SwerveModuleIOSim(SWERVE_MODULES[2].name, SWERVE_MODULES[2]),
                    SwerveModuleIOSim(SWERVE_MODULES[3].name, SWERVE_MODULES[3]),
                )
                vision_ios = [
                    VisionSubsystemIOSim(
                        cam.name, cam.transform, RobotState.get_sim_pose
                    )
                    for cam in CAMERAS
                ]
            case _:
                drive_io = DriveIO()
                module_ios = (
                    SwerveModuleIO(SWERVE_MODULES[0].name),
                    SwerveModuleIO(SWERVE_MODULES[1].name),
                    SwerveModuleIO(SWERVE_MODULES[2].name),
                    SwerveModuleIO(SWERVE_MODULES[3].name),
                )
                vision_ios = [VisionSubsystemIO() for _ in CAMERAS]

        self.drive = DriveSubsystem(drive_io, module_ios)
        self.vision = VisionSubsystem(RobotState.add_vision_measurement, vision_ios)

        self.driver_disconnected = get_or_create_alert(
            "Alerts",
            "driver-disconnected",
            "Driver controller disconnected (port 0)",
            Alert.Level.MEDIUM,
        )
        self.dead_in_the_water_alert = get_or_create_alert(
            "Alerts",
            "no-auto-selected",
            "No auto selected!!!",
            Alert.Level.MEDIUM,
        )
        self.usb_alert = get_or_create_alert(
            "Alerts",
            "no-usb-drive",
            "No USB Drive in robot!",
            Alert.Level.HIGH,
        )
        if wpilib.RobotBase.is_real() and not os.path.exists("/U/logs"):
            self.usb_alert.set(True)
        self.preflight_alert = get_or_create_alert(
            "Alerts",
            "preflight-incomplete",
            "preflight checking not complete",
            Alert.Level.HIGH,
        )

        self.preflight = PreflightChecklist()

        self.nothing_auto = commands2.WaitCommand(AUTO_DURATION)
        self.chooser: LoggedNetworkChooser[commands2.Command | str] = (
            LoggedNetworkChooser("Autonomous")
        )
        self.auto_names: dict[str, str] = {}
        self._constructed_autos: dict[str, commands2.Command] = {}

        if PathPlannerAuto is not None:
            paths_path = os.path.join(
                wpilib.get_deploy_directory(), "pathplanner", "autos"
            )
            if os.path.isdir(paths_path):
                for file in os.listdir(paths_path):
                    name, ext = os.path.splitext(file)
                    if ext.lower() == ".auto":
                        self.auto_names[name] = name
                        self.chooser.add(name, name)
        else:
            self.chooser.add(
                "Fallback Drive Forward",
                Commands.run(
                    lambda: self.drive.arcade_drive_with_factors(
                        0.25,
                        0.0,
                        0.0,
                        DriveSubsystem.CoordinateMode.RobotRelative,
                    ),
                    self.drive,
                )
                .with_timeout(2.0)
                .finally_do(
                    lambda _interrupted: self.drive.arcade_drive_with_factors(
                        0.0,
                        0.0,
                        0.0,
                        DriveSubsystem.CoordinateMode.RobotRelative,
                    )
                )
                .with_name("Fallback Drive Forward"),
            )

        self.chooser.add_default("Do Nothing Auto", self.nothing_auto)
        self.chooser.on_change(self._on_auto_change)

        self.oi = OperatorInterface()
        self.configure_button_bindings()
        wpilib.DriverStationBackend.silence_joystick_connection_alert(True)

    def _on_auto_change(self, new_auto: commands2.Command | str) -> None:
        if (
            PathPlannerAuto is not None
            and isinstance(new_auto, str)
            and new_auto in self.auto_names
        ):
            auto = self._get_or_build_pathplanner_auto(new_auto)
            starting_pose = getattr(auto, "_startingPose", None)
            if starting_pose is not None:
                RobotState.set_autonomous_starting_location(
                    fliputil.field_pose(starting_pose)
                )

    def _get_or_build_pathplanner_auto(self, name: str) -> commands2.Command | None:
        if name not in self._constructed_autos:
            try:
                assert PathPlannerAuto is not None
                self._constructed_autos[name] = PathPlannerAuto(name)
            except Exception as exc:  # pylint: disable=broad-exception-caught
                print(f"[RobotContainer] Skipping auto '{name}': {exc}")
                return None
        return self._constructed_autos[name]

    def disabled_periodic(self) -> None:
        self.preflight.update()

    def robot_periodic(self) -> None:
        RobotState.periodic(
            self.drive.get_raw_rotation(),
            wpilib.RobotController.get_time() * 1e-9,
            self.drive.get_angular_velocity(),
            self.drive.get_field_relative_speeds(),
            self.drive.get_module_positions(),
        )
        LoggedTunableNumber.update_all()
        AutoUpdateGroup.update_all()
        self.update_alerts()

    def configure_button_bindings(self) -> None:
        self.drive.set_default_command(
            AbsoluteRelativeDrive(
                self.drive,
                self.oi.driver_y,
                self.oi.driver_x,
                self.oi.driver_rotation_x,
                self.oi.driver_rotation_y,
            )
        )
        self.configure_xbox_controller_binds()

    def configure_xbox_controller_binds(self) -> None:
        driver = self.oi.driver_controller
        driver.right_bumper().while_true(
            AngleAlignDrive(self.drive, self.oi.driver_y, self.oi.driver_x).repeatedly()
        )
        driver.dpad_down().on_true(
            ResetGyro(self.drive).and_then(
                self.oi.rumble_controllers_command().with_timeout(0.5)
            )
        )
        driver.dpad_up().on_true(
            ResetDrive(self.drive, Pose2d(0, 0, 0)).and_then(
                self.oi.rumble_controllers_command().with_timeout(0.5)
            )
        )
        driver.x().while_true(DefenseState(self.drive))

    def update_alerts(self) -> None:
        self.driver_disconnected.set(
            not self.oi.driver_controller.get_hid().is_connected()
        )
        selected = self.chooser.get_selected()
        self.dead_in_the_water_alert.set(
            selected is None or selected == self.nothing_auto
        )
        self.preflight_alert.set(not self.preflight.is_complete)

    def get_autonomous_command(self) -> commands2.Command:
        selected = self.chooser.get_selected()
        if selected is None:
            return self.nothing_auto
        if isinstance(selected, commands2.Command):
            return selected
        if (
            PathPlannerAuto is not None
            and isinstance(selected, str)
            and selected in self.auto_names
        ):
            return self._get_or_build_pathplanner_auto(selected) or self.nothing_auto
        return self.nothing_auto
