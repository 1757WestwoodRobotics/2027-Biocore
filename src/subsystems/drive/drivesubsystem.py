from enum import Enum, auto
from typing import cast

from commands2 import Subsystem
from pykit.autolog import autolog_output, autologgable_output
from pykit.logger import Logger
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

from constants import ROBOT_UPDATE_PERIOD
from constants.drive import (
    BACK_LEFT_WHEEL_POSITION,
    BACK_RIGHT_WHEEL_POSITION,
    DRIVE_ANGULAR_VELOCITY_COEFF,
    DRIVE_KINEMATICS,
    FRONT_LEFT_WHEEL_POSITION,
    FRONT_RIGHT_WHEEL_POSITION,
    MAX_FORWARD_LINEAR_VELOCITY,
    MAX_ROTATION_ANGULAR_VELOCITY,
    MAX_SIDEWAYS_LINEAR_VELOCITY,
    MAX_WHEEL_LINEAR_VELOCITY,
    SWERVE_MODULES,
)
from constants.trajectory import (
    PATH_FOLLOWING_ROTATION,
    PATH_FOLLOWING_TRANSLATION_AUTO,
)
from robotstate import RobotState
from subsystems.drive.driveio import DriveIO
from subsystems.drive.swervemodule import SwerveModule
from subsystems.drive.swervemoduleio import SwerveModuleIO
from util import convenientmath, logtracer

_DEFENSE_WHEEL_ANGLES: tuple[Rotation2d, Rotation2d, Rotation2d, Rotation2d] = (
    FRONT_LEFT_WHEEL_POSITION.angle() or Rotation2d(),
    FRONT_RIGHT_WHEEL_POSITION.angle() or Rotation2d(),
    BACK_LEFT_WHEEL_POSITION.angle() or Rotation2d(),
    BACK_RIGHT_WHEEL_POSITION.angle() or Rotation2d(),
)


@autologgable_output
class DriveSubsystem(Subsystem):
    """Holonomic 4-corner swerve drivetrain subsystem."""

    class CoordinateMode(Enum):
        ROBOT_RELATIVE = auto()
        FIELD_RELATIVE = auto()

    def __init__(
        self,
        io: DriveIO,
        module_io: tuple[
            SwerveModuleIO, SwerveModuleIO, SwerveModuleIO, SwerveModuleIO
        ],
    ) -> None:
        super().__init__()
        self.set_name(type(self).__name__)
        self.io = io
        self.inputs = DriveIO.DriveIOInputs()

        self.modules = tuple(
            SwerveModule(cfg.name, mod_io)
            for cfg, mod_io in zip(SWERVE_MODULES, module_io)
        )
        (
            self.front_left_module,
            self.front_right_module,
            self.back_left_module,
            self.back_right_module,
        ) = self.modules

        self.raw_gyro_rotation = Rotation2d()
        self.last_module_positions = self.get_module_positions()
        self.field_speeds = ChassisVelocities()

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
                    PATH_FOLLOWING_TRANSLATION_AUTO,
                    PATH_FOLLOWING_ROTATION,
                ),
                RobotConfig.fromGUISettings(),
                lambda: MatchState.get_alliance() == Alliance.RED,
                self,
            )

        self.expected_swerve_states: tuple[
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
    ) -> tuple[
        SwerveModuleVelocity,
        SwerveModuleVelocity,
        SwerveModuleVelocity,
        SwerveModuleVelocity,
    ]:
        return self.expected_swerve_states

    def get_raw_rotation(self) -> Rotation2d:
        return self.raw_gyro_rotation

    def defense_state(self) -> None:
        for module, angle in zip(self.modules, _DEFENSE_WHEEL_ANGLES):
            module.set_wheel_linear_velocity_target(0)
            module.set_swerve_angle_target(angle)

    @autolog_output(key="Robot/relSpeeds")
    def get_robot_relative_speeds(self) -> ChassisVelocities:
        return DRIVE_KINEMATICS.to_chassis_velocities(self.get_module_states())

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
    ) -> tuple[
        SwerveModuleVelocity,
        SwerveModuleVelocity,
        SwerveModuleVelocity,
        SwerveModuleVelocity,
    ]:
        return (
            self.front_left_module.state,
            self.front_right_module.state,
            self.back_left_module.state,
            self.back_right_module.state,
        )

    def reset_swerve_modules(self) -> None:
        for module in self.modules:
            module.reset()

    def apply_states(
        self,
        module_states: tuple[
            SwerveModuleVelocity,
            SwerveModuleVelocity,
            SwerveModuleVelocity,
            SwerveModuleVelocity,
        ],
    ) -> None:
        desaturated = cast(
            tuple[
                SwerveModuleVelocity,
                SwerveModuleVelocity,
                SwerveModuleVelocity,
                SwerveModuleVelocity,
            ],
            tuple(
                SwerveDrive4Kinematics.desaturate_wheel_velocities(
                    module_states, MAX_WHEEL_LINEAR_VELOCITY
                )
            ),
        )
        self.expected_swerve_states = desaturated
        for module, state in zip(self.modules, desaturated):
            module.apply_state(state)

    @autolog_output(key="Robot/velocity")
    def get_angular_velocity(self) -> float:
        """Current robot yaw angular velocity in rad/s."""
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
            self.front_left_module.position,
            self.front_right_module.position,
            self.back_left_module.position,
            self.back_right_module.position,
        )

    def periodic(self) -> None:
        with logtracer.trace("DriveSubsystemPeriodic"):
            self.io.update_inputs(self.inputs)
            logtracer.record("IOUpdate")
            positions = self.get_module_positions()
            if self.inputs.connected:
                self.raw_gyro_rotation = Rotation2d(self.inputs.gyro_yaw_rad)
            else:
                self.raw_gyro_rotation += Rotation2d(
                    DRIVE_KINEMATICS.to_twist2d(
                        self.last_module_positions, positions
                    ).dtheta
                )
            self.last_module_positions = positions
            logtracer.record("StateUpdate")
            Logger.process_inputs("Drive", self.inputs)
            logtracer.record("LoggerProcessInputs")

        for module in self.modules:
            module.periodic()

    def arcade_drive_with_factors(
        self,
        forward_speed_factor: float,
        sideways_speed_factor: float,
        rotation_speed_factor: float,
        coordinate_mode: CoordinateMode,
    ) -> None:
        """Drive the robot using normalized [-1, 1] translational and rotational factors."""
        forward_speed_factor = convenientmath.clamp(forward_speed_factor, -1, 1)
        sideways_speed_factor = convenientmath.clamp(sideways_speed_factor, -1, 1)
        rotation_speed_factor = convenientmath.clamp(rotation_speed_factor, -1, 1)

        combined_linear = Translation2d(
            forward_speed_factor, sideways_speed_factor
        ).norm()
        if combined_linear > 1.0:
            forward_speed_factor /= combined_linear
            sideways_speed_factor /= combined_linear

        chassis_speeds = ChassisVelocities(
            forward_speed_factor * MAX_FORWARD_LINEAR_VELOCITY,
            sideways_speed_factor * MAX_SIDEWAYS_LINEAR_VELOCITY,
            rotation_speed_factor * MAX_ROTATION_ANGULAR_VELOCITY,
        )
        self.arcade_drive_with_speeds(chassis_speeds, coordinate_mode)

    def drive_path_planned(
        self, chassis_speeds: ChassisVelocities, _feed_forward: object
    ) -> None:
        self.arcade_drive_with_speeds(
            chassis_speeds, DriveSubsystem.CoordinateMode.ROBOT_RELATIVE
        )

    @autolog_output(key="drive/fieldSpeeds")
    def chassis_speeds(self) -> ChassisVelocities:
        return self.field_speeds

    def arcade_drive_with_speeds(
        self, chassis_speeds: ChassisVelocities, coordinate_mode: CoordinateMode
    ) -> None:
        Logger.record_output("drive/swerve/commandedSpeeds", chassis_speeds)
        discretized_speeds = chassis_speeds.discretize(ROBOT_UPDATE_PERIOD)

        if coordinate_mode is DriveSubsystem.CoordinateMode.ROBOT_RELATIVE:
            robot_chassis_speeds = discretized_speeds
        else:
            robot_chassis_speeds = discretized_speeds.to_robot_relative(
                RobotState.get_rotation()
                + Rotation2d(self.get_angular_velocity() * DRIVE_ANGULAR_VELOCITY_COEFF)
            )

        self.field_speeds = robot_chassis_speeds.to_field_relative(
            RobotState.get_rotation()
        )

        module_states = DRIVE_KINEMATICS.to_swerve_module_velocities(
            robot_chassis_speeds
        )
        self.apply_states(module_states)
