from pykit.logger import Logger
from pykit.wpilog.usbdriveutil import USBDriveUtil
from wpimath import Pose2d
import wpilib
from wpiutil import Alert

from commands.defensestate import DefenseState
from commands.drive.absoluterelativedrive import AbsoluteRelativeDrive
from commands.drive.anglealign import AngleAlignDrive
from commands.resetdrive import ResetDrive
from commands.resetgyro import ResetGyro
from constants import ROBOT_MODE, RobotMode
from constants.drive import SWERVE_MODULES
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
from util.alertutil import get_or_create_alert


class RobotContainer:
    """Declares subsystems, alerts, and controller bindings."""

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
        self.preflight_alert = get_or_create_alert(
            "Alerts",
            "preflight-incomplete",
            "preflight checking not complete",
            Alert.Level.HIGH,
        )
        self.receiver_queue_alert = get_or_create_alert(
            "Alerts",
            "logger-queue-fault",
            "Logger receiver queue full; frames dropped.",
            Alert.Level.HIGH,
        )
        self.console_fault_alert = get_or_create_alert(
            "Alerts",
            "logger-console-fault",
            "SystemCore console capture failed.",
            Alert.Level.MEDIUM,
        )

        self.preflight = PreflightChecklist()
        self.auto_selected = False

        self.oi = OperatorInterface()
        self.configure_button_bindings()
        wpilib.DriverStationBackend.silence_joystick_connection_alert(True)

    def disabled_periodic(self) -> None:
        Logger.run_every_n(10, self.preflight.update)

    def robot_periodic(self) -> None:
        RobotState.periodic(
            self.drive.get_raw_rotation(),
            wpilib.RobotController.get_time() * 1e-9,
            self.drive.get_angular_velocity(),
            self.drive.get_field_relative_speeds(),
            self.drive.get_module_positions(),
        )
        Logger.run_every_n(10, self.update_alerts)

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
        self.dead_in_the_water_alert.set(not self.auto_selected)
        self.preflight_alert.set(not self.preflight.is_complete)
        if wpilib.RobotBase.is_real():
            Logger.run_every_n(
                50, lambda: self.usb_alert.set(not USBDriveUtil.is_usb_mounted("/U"))
            )
        self.receiver_queue_alert.set(Logger.get_receiver_queue_fault())
        self.console_fault_alert.set(Logger.get_console_fault())
