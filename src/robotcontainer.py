import os

from commands2.button import CommandXboxController
from pykit.networktables.loggednetworkchooser import LoggedNetworkChooser

import commands2
import commands2.cmd as Commands
import wpilib
from wpimath import Pose2d
from wpiutil import Alert

try:
    from pathplannerlib.auto import PathPlannerAuto
except ImportError:
    PathPlannerAuto = None

from commands.defensestate import DefenseState
from commands.drive.absoluterelativedrive import AbsoluteRelativeDrive
from commands.drive.anglealign import AngleAlignDrive
from commands.resetdrive import ResetDrive
from commands.resetgyro import ResetGyro
from operatorinterface import OperatorInterface
from preflight import PreflightChecklist
from robotstate import RobotState
from subsystems.drive.driveio import DriveIO
from subsystems.drive.driveiopigeon import DriveIOPigeon
from subsystems.drive.drivesubsystem import DriveSubsystem
from subsystems.drive.swervemoduleio import SwerveModuleConfigParams, SwerveModuleIO
from subsystems.drive.swervemoduleiosim import SwerveModuleIOSim
from subsystems.drive.swervemoduleiotalonfx import SwerveModuleIOCTRE
from subsystems.vision.visionio import VisionSubsystemIO
from subsystems.vision.visioniolimelight import VisionSubsystemIOLimelight
from subsystems.vision.visioniosim import VisionSubsystemIOSim
from subsystems.vision.visionsubsystem import VisionSubsystem

from constants import RobotModes, kRobotMode
from constants.drive import (
    kBackLeftAbsoluteEncoderOffset,
    kBackLeftDriveInverted,
    kBackLeftDriveMotorId,
    kBackLeftModuleName,
    kBackLeftSteerEncoderId,
    kBackLeftSteerInverted,
    kBackLeftSteerMotorId,
    kBackRightAbsoluteEncoderOffset,
    kBackRightDriveInverted,
    kBackRightDriveMotorId,
    kBackRightModuleName,
    kBackRightSteerEncoderId,
    kBackRightSteerInverted,
    kBackRightSteerMotorId,
    kCANivoreCANBus,
    kDriveGearingRatio,
    kFrontLeftAbsoluteEncoderOffset,
    kFrontLeftDriveInverted,
    kFrontLeftDriveMotorId,
    kFrontLeftModuleName,
    kFrontLeftSteerEncoderId,
    kFrontLeftSteerInverted,
    kFrontLeftSteerMotorId,
    kFrontRightAbsoluteEncoderOffset,
    kFrontRightDriveInverted,
    kFrontRightDriveMotorId,
    kFrontRightModuleName,
    kFrontRightSteerEncoderId,
    kFrontRightSteerInverted,
    kFrontRightSteerMotorId,
    kSteerGearingRatioMk5i,
)
from constants.field import kAutoDuration
from constants.vision import (
    kRobotToBLCameraTransform,
    kRobotToBRCameraTransform,
    kRobotToFLCameraTransform,
    kRobotToFRCameraTransform,
)
from util.alertutil import get_or_create_alert
from util.fliputil import FlipUtil
from util.logtunablenumber import AutoUpdateGroup, LoggedTunableNumber

_CAMERA_CONFIGS = (
    ("limelight-fl", kRobotToFLCameraTransform),
    ("limelight-fr", kRobotToFRCameraTransform),
    ("limelight-bl", kRobotToBLCameraTransform),
    ("limelight-br", kRobotToBRCameraTransform),
)


class RobotContainer:
    """
    This class is where the bulk of the robot should be declared. Since Command-based is a
    "declarative" paradigm, very little robot logic should actually be handled in the :class:`.Robot`
    periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
    subsystems, commands, and button mappings) should be declared here.
    """

    # pylint: disable-next=too-many-statements
    def __init__(self) -> None:
        module_configs = (
            (
                kFrontLeftModuleName,
                SwerveModuleConfigParams(
                    kFrontLeftDriveMotorId,
                    kFrontLeftDriveInverted,
                    kDriveGearingRatio,
                    kFrontLeftSteerMotorId,
                    kFrontLeftSteerInverted,
                    kSteerGearingRatioMk5i,
                    kFrontLeftSteerEncoderId,
                    kFrontLeftAbsoluteEncoderOffset,
                    kCANivoreCANBus,
                ),
            ),
            (
                kFrontRightModuleName,
                SwerveModuleConfigParams(
                    kFrontRightDriveMotorId,
                    kFrontRightDriveInverted,
                    kDriveGearingRatio,
                    kFrontRightSteerMotorId,
                    kFrontRightSteerInverted,
                    kSteerGearingRatioMk5i,
                    kFrontRightSteerEncoderId,
                    kFrontRightAbsoluteEncoderOffset,
                    kCANivoreCANBus,
                ),
            ),
            (
                kBackLeftModuleName,
                SwerveModuleConfigParams(
                    kBackLeftDriveMotorId,
                    kBackLeftDriveInverted,
                    kDriveGearingRatio,
                    kBackLeftSteerMotorId,
                    kBackLeftSteerInverted,
                    kSteerGearingRatioMk5i,
                    kBackLeftSteerEncoderId,
                    kBackLeftAbsoluteEncoderOffset,
                    kCANivoreCANBus,
                ),
            ),
            (
                kBackRightModuleName,
                SwerveModuleConfigParams(
                    kBackRightDriveMotorId,
                    kBackRightDriveInverted,
                    kDriveGearingRatio,
                    kBackRightSteerMotorId,
                    kBackRightSteerInverted,
                    kSteerGearingRatioMk5i,
                    kBackRightSteerEncoderId,
                    kBackRightAbsoluteEncoderOffset,
                    kCANivoreCANBus,
                ),
            ),
        )

        match kRobotMode:
            case RobotModes.REAL:
                self.drive = DriveSubsystem(
                    DriveIOPigeon(),
                    (
                        SwerveModuleIOCTRE(*module_configs[0]),
                        SwerveModuleIOCTRE(*module_configs[1]),
                        SwerveModuleIOCTRE(*module_configs[2]),
                        SwerveModuleIOCTRE(*module_configs[3]),
                    ),
                )
                self.vision = VisionSubsystem(
                    RobotState.add_vision_measurement,
                    [
                        VisionSubsystemIOLimelight(
                            name, transform, RobotState.get_rotation
                        )
                        for name, transform in _CAMERA_CONFIGS
                    ],
                )
            case RobotModes.SIMULATION:
                self.drive = DriveSubsystem(
                    DriveIO(),
                    (
                        SwerveModuleIOSim(*module_configs[0]),
                        SwerveModuleIOSim(*module_configs[1]),
                        SwerveModuleIOSim(*module_configs[2]),
                        SwerveModuleIOSim(*module_configs[3]),
                    ),
                )
                self.vision = VisionSubsystem(
                    RobotState.add_vision_measurement,
                    [
                        VisionSubsystemIOSim(name, transform, RobotState.get_sim_pose)
                        for name, transform in _CAMERA_CONFIGS
                    ],
                )
            case _:
                self.drive = DriveSubsystem(
                    DriveIO(),
                    (
                        SwerveModuleIO("Front Left"),
                        SwerveModuleIO("Front Right"),
                        SwerveModuleIO("Back Left"),
                        SwerveModuleIO("Back Right"),
                    ),
                )
                self.vision = VisionSubsystem(
                    RobotState.add_vision_measurement,
                    [VisionSubsystemIO() for _ in _CAMERA_CONFIGS],
                )

        # Alerts
        self.driverDisconnected = get_or_create_alert(
            "Alerts",
            "driver-disconnected",
            "Driver controller disconnected (port 0)",
            Alert.Level.MEDIUM,
        )
        self.deadInTheWaterAlert = get_or_create_alert(
            "Alerts",
            "no-auto-selected",
            "No auto selected!!!",
            Alert.Level.MEDIUM,
        )
        self.usbAlert = get_or_create_alert(
            "Alerts",
            "no-usb-drive",
            "No USB Drive in robot!",
            Alert.Level.HIGH,
        )
        if wpilib.RobotBase.is_real() and not os.path.exists("/U/logs"):
            self.usbAlert.set(True)
        self.preflightAlert = get_or_create_alert(
            "Alerts",
            "preflight-incomplete",
            "preflight checking not complete",
            Alert.Level.HIGH,
        )

        # Preflight checklist
        self.preflight = PreflightChecklist()

        # Autonomous routines
        self.nothingAuto = commands2.WaitCommand(kAutoDuration)
        self.chooser: LoggedNetworkChooser[commands2.Command | str] = (
            LoggedNetworkChooser("Autonomous")
        )
        self.autoNames: dict[str, str] = {}
        self._constructedAutos: dict[str, commands2.Command] = {}

        if PathPlannerAuto is not None:
            paths_path = os.path.join(
                wpilib.get_deploy_directory(), "pathplanner", "autos"
            )
            if os.path.isdir(paths_path):
                for file in os.listdir(paths_path):
                    name, ext = os.path.splitext(file)
                    if ext.lower() != ".auto":
                        continue
                    self.autoNames[name] = name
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

        self.chooser.add_default("Do Nothing Auto", self.nothingAuto)

        def change_start(new_auto: commands2.Command | str) -> None:
            if (
                PathPlannerAuto is not None
                and isinstance(new_auto, str)
                and new_auto in self.autoNames
            ):
                if new_auto not in self._constructedAutos:
                    try:
                        self._constructedAutos[new_auto] = PathPlannerAuto(new_auto)
                    except Exception as exc:  # pylint: disable=broad-exception-caught
                        print(f"[RobotContainer] Skipping auto '{new_auto}': {exc}")
                        return
                auto = self._constructedAutos[new_auto]
                starting_pose = getattr(auto, "_startingPose", None)
                if starting_pose is not None:
                    RobotState.set_autonomous_starting_location(
                        FlipUtil.field_pose(starting_pose)
                    )

        self.chooser.on_change(change_start)

        self.oi = OperatorInterface()
        self.configure_button_bindings()

        wpilib.DriverStationBackend.silence_joystick_connection_alert(True)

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
                self.oi.driverY,
                self.oi.driverX,
                self.oi.driverRotationX,
                self.oi.driverRotationY,
            )
        )

        self.configure_xbox_controller_binds()

    def configure_xbox_controller_binds(self) -> None:
        assert isinstance(self.oi.driverController, CommandXboxController)
        self.oi.driverController.right_bumper().while_true(
            AngleAlignDrive(
                self.drive,
                self.oi.driverY,
                self.oi.driverX,
            ).repeatedly()
        )
        self.oi.driverController.dpad_down().on_true(
            ResetGyro(self.drive).and_then(
                self.oi.rumble_controllers_command().with_timeout(0.5)
            )
        )
        self.oi.driverController.dpad_up().on_true(
            ResetDrive(self.drive, Pose2d(0, 0, 0)).and_then(
                self.oi.rumble_controllers_command().with_timeout(0.5)
            )
        )
        self.oi.driverController.x().while_true(DefenseState(self.drive))

    def update_alerts(self) -> None:
        self.driverDisconnected.set(
            not self.oi.driverController.get_hid().is_connected()
        )
        selected = self.chooser.get_selected()
        self.deadInTheWaterAlert.set(selected is None or selected == self.nothingAuto)
        self.preflightAlert.set(not self.preflight.is_complete())

    def get_autonomous_command(self) -> commands2.Command:
        selected = self.chooser.get_selected()
        if selected is None:
            return self.nothingAuto
        if isinstance(selected, commands2.Command):
            return selected
        if (
            PathPlannerAuto is not None
            and isinstance(selected, str)
            and selected in self.autoNames
        ):
            if selected not in self._constructedAutos:
                try:
                    self._constructedAutos[selected] = PathPlannerAuto(selected)
                except Exception as exc:  # pylint: disable=broad-exception-caught
                    print(f"[RobotContainer] Failed to build auto '{selected}': {exc}")
                    return self.nothingAuto
            return self._constructedAutos[selected]
        return self.nothingAuto
