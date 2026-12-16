from enum import Enum, auto

from typing import Tuple, cast
from commands2 import Subsystem

from pykit.logger import Logger
from pykit.autolog import autolog_output, autologgable_output

from wpilib import Alliance, MatchState, RobotBase
from wpimath import (
    ChassisVelocities,
    Rotation2d,
    SwerveDrive4Kinematics,
    SwerveModulePosition,
    SwerveModuleVelocity,
    Translation2d,
)

try:
    from pathplannerlib.auto import AutoBuilder
    from pathplannerlib.controller import PPHolonomicDriveController
    from pathplannerlib.path import RobotConfig
except ImportError:
    AutoBuilder = None
    PPHolonomicDriveController = None
    RobotConfig = None

from robotstate import RobotState
from subsystems.drive.swervemodule import SwerveModule
from subsystems.drive.driveio import DriveIO
from subsystems.drive.swervemoduleio import SwerveModuleIO

from constants import kRobotUpdatePeriod
from constants.drive import (
    kFrontLeftModuleName,
    kFrontRightModuleName,
    kBackLeftModuleName,
    kBackRightModuleName,
    kMaxWheelLinearVelocity,
    kMaxForwardLinearVelocity,
    kMaxSidewaysLinearVelocity,
    kMaxRotationAngularVelocity,
    kDriveAngularVelocityCoeff,
    kDriveKinematics,
    kFrontLeftWheelPosition,
    kFrontRightWheelPosition,
    kBackLeftWheelPosition,
    kBackRightWheelPosition,
)
from constants.trajectory import (
    kPathFollowingTranslationConstantsAuto,
    kPathFollowingRotationConstants,
)
from util.logtracer import LogTracer
from util import convenientmath


# pylint: disable-next=too-many-instance-attributes
@autologgable_output
class DriveSubsystem(Subsystem):
    class CoordinateMode(Enum):
        RobotRelative = auto()
        FieldRelative = auto()

    def __init__(
        self,
        io: DriveIO,
        module_io: Tuple[
            SwerveModuleIO, SwerveModuleIO, SwerveModuleIO, SwerveModuleIO
        ],
    ) -> None:
        Subsystem.__init__(self)
        self.set_name(type(self).__name__)
        self.io = io
        self.inputs = DriveIO.DriveIOInputs()

        front_left_io, front_right_io, back_left_io, back_right_io = module_io
        self.frontLeftModule = SwerveModule(
            kFrontLeftModuleName,
            front_left_io,
        )
        self.frontRightModule = SwerveModule(
            kFrontRightModuleName,
            front_right_io,
        )
        self.backLeftModule = SwerveModule(
            kBackLeftModuleName,
            back_left_io,
        )
        self.backRightModule = SwerveModule(
            kBackRightModuleName,
            back_right_io,
        )

        self.modules = (
            self.frontLeftModule,
            self.frontRightModule,
            self.backLeftModule,
            self.backRightModule,
        )

        self.rawGyroRotation = Rotation2d()
        self.lastModulePositions = self.get_module_positions()
        self.fieldSpeeds = ChassisVelocities()

        if (
            AutoBuilder is not None
            and PPHolonomicDriveController is not None
            and RobotConfig is not None
        ):
            AutoBuilder.configure(
                RobotState.get_field_pose,
                RobotState.reset_pose,
                self.get_robot_relative_speeds,
                self.drive_path_planned,
                PPHolonomicDriveController(
                    kPathFollowingTranslationConstantsAuto,
                    kPathFollowingRotationConstants,
                ),
                RobotConfig.fromGUISettings(),
                lambda: MatchState.get_alliance() == Alliance.RED,
                self,
            )

        self.expectedSwerveStates: tuple[
            SwerveModuleVelocity,
            SwerveModuleVelocity,
            SwerveModuleVelocity,
            SwerveModuleVelocity,
        ] = (
            SwerveModuleVelocity(),
            SwerveModuleVelocity(),
            SwerveModuleVelocity(),
            SwerveModuleVelocity(),
        )

    @autolog_output(key="drive/swerve/expected")
    def get_swerve_expected_state(
        self,
    ) -> Tuple[
        SwerveModuleVelocity,
        SwerveModuleVelocity,
        SwerveModuleVelocity,
        SwerveModuleVelocity,
    ]:
        return self.expectedSwerveStates

    def get_raw_rotation(self) -> Rotation2d:
        return self.rawGyroRotation

    def defense_state(self) -> None:
        def set_module_to(module: SwerveModule, angle: Rotation2d) -> None:
            module.set_wheel_linear_velocity_target(0)
            module.set_swerve_angle_target(angle)

        set_module_to(
            self.frontLeftModule, kFrontLeftWheelPosition.angle() or Rotation2d()
        )
        set_module_to(
            self.frontRightModule, kFrontRightWheelPosition.angle() or Rotation2d()
        )
        set_module_to(
            self.backLeftModule, kBackLeftWheelPosition.angle() or Rotation2d()
        )
        set_module_to(
            self.backRightModule, kBackRightWheelPosition.angle() or Rotation2d()
        )

    @autolog_output(key="Robot/relSpeeds")
    def get_robot_relative_speeds(self) -> ChassisVelocities:
        return kDriveKinematics.to_chassis_velocities(self.get_module_states())

    @autolog_output(key="Robot/speeds")
    def get_field_relative_speeds(self) -> ChassisVelocities:
        return cast(
            ChassisVelocities,
            self.get_robot_relative_speeds().to_field_relative(
                RobotState.get_rotation()
            ),
        )

    @autolog_output(key="drive/swerve/real")
    def get_module_states(
        self,
    ) -> Tuple[
        SwerveModuleVelocity,
        SwerveModuleVelocity,
        SwerveModuleVelocity,
        SwerveModuleVelocity,
    ]:
        return (
            self.frontLeftModule.get_state(),
            self.frontRightModule.get_state(),
            self.backLeftModule.get_state(),
            self.backRightModule.get_state(),
        )

    def reset_swerve_modules(self) -> None:
        for module in self.modules:
            module.reset()

    def apply_states(
        self,
        module_states: Tuple[
            SwerveModuleVelocity,
            SwerveModuleVelocity,
            SwerveModuleVelocity,
            SwerveModuleVelocity,
        ],
    ) -> None:
        (
            front_left_state,
            front_right_state,
            back_left_state,
            back_right_state,
        ) = SwerveDrive4Kinematics.desaturate_wheel_velocities(
            module_states, kMaxWheelLinearVelocity
        )

        self.expectedSwerveStates = (
            front_left_state,
            front_right_state,
            back_left_state,
            back_right_state,
        )
        self.frontLeftModule.apply_state(front_left_state)
        self.frontRightModule.apply_state(front_right_state)
        self.backLeftModule.apply_state(back_left_state)
        self.backRightModule.apply_state(back_right_state)

    @autolog_output(key="Robot/velocity")
    def get_angular_velocity(self) -> float:
        """radians"""
        if RobotBase.is_simulation() and not Logger.is_replay():
            return self.get_robot_relative_speeds().omega
        return self.inputs.gyro_yaw_rate_rad_per_sec

    def get_module_positions(
        self,
    ) -> tuple[
        SwerveModulePosition,
        SwerveModulePosition,
        SwerveModulePosition,
        SwerveModulePosition,
    ]:
        return (
            self.frontLeftModule.get_position(),
            self.frontRightModule.get_position(),
            self.backLeftModule.get_position(),
            self.backRightModule.get_position(),
        )

    def periodic(self) -> None:
        """
        Called periodically when it can be called. Updates the robot's
        odometry with sensor data.
        """
        LogTracer.reset_outer("DriveSubsystemPeriodic")
        self.io.update_inputs(self.inputs)
        LogTracer.record("IOUpdate")
        if self.inputs.connected:
            self.rawGyroRotation = Rotation2d(self.inputs.gyro_yaw_rad)
        else:
            self.rawGyroRotation += Rotation2d(
                kDriveKinematics.to_twist2d(
                    self.lastModulePositions, self.get_module_positions()
                ).dtheta
            )  # base the gyro off of the swerves
        self.lastModulePositions = self.get_module_positions()
        LogTracer.record("StateUpdate")
        Logger.process_inputs("Drive", self.inputs)
        LogTracer.record("LoggerProcessInputs")
        LogTracer.record_total()

        for module in self.modules:
            module.periodic()

    def arcade_drive_with_factors(
        self,
        forward_speed_factor: float,
        sideways_speed_factor: float,
        rotation_speed_factor: float,
        coordinate_mode: CoordinateMode,
    ) -> None:
        """
        Drives the robot using arcade controls.
        """
        forward_speed_factor = convenientmath.clamp(forward_speed_factor, -1, 1)
        sideways_speed_factor = convenientmath.clamp(sideways_speed_factor, -1, 1)
        rotation_speed_factor = convenientmath.clamp(rotation_speed_factor, -1, 1)

        combined_linear_factor = Translation2d(
            forward_speed_factor, sideways_speed_factor
        ).norm()

        # prevent combined forward & sideways inputs from exceeding the max linear velocity
        if combined_linear_factor > 1.0:
            forward_speed_factor = forward_speed_factor / combined_linear_factor
            sideways_speed_factor = sideways_speed_factor / combined_linear_factor

        chassis_speeds = ChassisVelocities(
            forward_speed_factor * kMaxForwardLinearVelocity,
            sideways_speed_factor * kMaxSidewaysLinearVelocity,
            rotation_speed_factor * kMaxRotationAngularVelocity,
        )

        self.arcade_drive_with_speeds(chassis_speeds, coordinate_mode)

    def drive_path_planned(
        self, chassis_speeds: ChassisVelocities, _feed_forward: object
    ) -> None:
        self.arcade_drive_with_speeds(
            chassis_speeds, DriveSubsystem.CoordinateMode.RobotRelative
        )

    @autolog_output(key="drive/fieldSpeeds")
    def chassis_speeds(self) -> ChassisVelocities:
        return self.fieldSpeeds

    def arcade_drive_with_speeds(
        self, chassis_speeds: ChassisVelocities, coordinate_mode: CoordinateMode
    ) -> None:
        Logger.record_output("drive/swerve/commandedSpeeds", chassis_speeds)
        discretized_speeds = chassis_speeds.discretize(kRobotUpdatePeriod)

        if coordinate_mode is DriveSubsystem.CoordinateMode.RobotRelative:
            robot_chassis_speeds = discretized_speeds
        else:
            robot_chassis_speeds = discretized_speeds.to_robot_relative(
                RobotState.get_rotation()
                + Rotation2d(self.get_angular_velocity() * kDriveAngularVelocityCoeff)
            )

        self.fieldSpeeds = robot_chassis_speeds.to_field_relative(
            RobotState.get_rotation()
        )

        module_states = kDriveKinematics.to_swerve_module_velocities(
            robot_chassis_speeds
        )
        self.apply_states(module_states)
