from dataclasses import dataclass

from pykit.autolog import autolog
from wpimath import Rotation2d


class SwerveModuleIO:
    """Hardware abstraction interface for a single swerve module."""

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
        """Set the swerve module steer encoder angle."""

    def set_wheel_linear_velocity_target(
        self, wheel_linear_velocity_target: float
    ) -> None:
        """Set the wheel angular velocity target in rad/s."""

    def set_swerve_angle_target(self, swerve_angle_target: Rotation2d) -> None:
        """Set the swerve module steer angle target."""
