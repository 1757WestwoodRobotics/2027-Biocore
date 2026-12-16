from dataclasses import dataclass
from phoenix6 import CANBus
from pykit.autolog import autolog
from wpimath import Rotation2d
from constants import kRioCANBus


@dataclass
class SwerveModuleConfigParams:
    swerveEncoderOffset: float
    swerveEncoderID: int
    driveMotorID: int
    driveMotorInverted: bool
    driveGearing: float
    steerMotorID: int
    steerMotorInverted: bool
    steerGearing: float
    canbus: CANBus = kRioCANBus

    # pylint:disable-next=too-many-arguments, too-many-positional-arguments
    def __init__(
        self,
        drive_motor_id: int,
        drive_motor_inverted: bool,
        drive_gearing: float,
        steer_motor_id: int,
        steer_motor_inverted: bool,
        steer_gearing: float,
        swerve_encoder_id: int,
        swerve_encoder_offset: float,
        canbus: CANBus = kRioCANBus,
    ) -> None:
        self.driveMotorID = drive_motor_id
        self.driveMotorInverted = drive_motor_inverted
        self.driveGearing = drive_gearing
        self.steerMotorID = steer_motor_id
        self.steerMotorInverted = steer_motor_inverted
        self.steerGearing = steer_gearing
        self.swerveEncoderID = swerve_encoder_id
        self.swerveEncoderOffset = swerve_encoder_offset
        self.canbus = canbus


class SwerveModuleIO:
    @autolog
    @dataclass
    class SwerveModuleIOInputs:
        driveconnected: bool = False
        steerconnected: bool = False
        encoderconnected: bool = False

        drive_position: float = 0.0  # rad
        drive_velocity: float = 0.0  # rad / sec
        drive_applied: float = 0.0  # volts
        drive_supply_current: float = 0.0  # amps
        drive_torque_current: float = 0.0  # amps

        turn_position: float = 0.0  # rad
        turn_velocity: float = 0.0  # rad / sec
        turn_applied: float = 0.0  # volts
        turn_supply_current: float = 0.0  # amps
        turn_torque_current: float = 0.0  # amps

        turn_absolute_position: float = 0.0  # rad

    def __init__(self, name: str) -> None:
        self.name = name

    def update_inputs(self, inputs: SwerveModuleIOInputs) -> None:
        """Update the swerve module I/O inputs."""

    def set_swerve_angle(self, swerve_angle: Rotation2d) -> None:
        """Set the swerve module angle."""

    def set_wheel_linear_velocity_target(
        self, wheel_linear_velocity_target: float
    ) -> None:
        """Set the swerve module wheel linear velocity."""

    def set_swerve_angle_target(self, swerve_angle_target: Rotation2d) -> None:
        """Set the swerve module angle target."""
