from pykit.logger import Logger
from wpimath import Rotation2d, SwerveModulePosition, SwerveModuleVelocity

from constants.drive import MIN_WHEEL_LINEAR_VELOCITY, WHEEL_RADIUS
from subsystems.drive.swervemoduleio import SwerveModuleIO
from util import logtracer


class SwerveModule:
    """High-level wrapper managing one swerve module's IO and closed-loop targets."""

    def __init__(self, name: str, io: SwerveModuleIO) -> None:
        self.name = name
        self.io = io
        self.inputs = SwerveModuleIO.SwerveModuleIOInputs()
        self.prev_position = SwerveModulePosition()

    def periodic(self) -> None:
        with logtracer.trace(f"SwerveModule/{self.name}"):
            self.prev_position = self.position
            logtracer.record("GetPosition")
            self.io.update_inputs(self.inputs)
            logtracer.record("UpdateInputs")
            Logger.process_inputs(f"Drive/Module{self.name}", self.inputs)
            logtracer.record("ProcessInputs")

    @property
    def swerve_angle(self) -> Rotation2d:
        return Rotation2d(self.inputs.turn_position)

    def set_swerve_angle(self, swerve_angle: Rotation2d) -> None:
        self.io.set_swerve_angle(swerve_angle)

    @property
    def swerve_encoder_angle(self) -> Rotation2d:
        return Rotation2d(self.inputs.turn_absolute_position)

    def set_swerve_angle_target(self, swerve_angle_target: Rotation2d) -> None:
        self.io.set_swerve_angle_target(swerve_angle_target)

    @property
    def wheel_linear_velocity(self) -> float:
        return self.inputs.drive_velocity * WHEEL_RADIUS

    @property
    def wheel_total_position(self) -> float:
        return self.inputs.drive_position * WHEEL_RADIUS

    def set_wheel_linear_velocity_target(
        self, wheel_linear_velocity_target: float
    ) -> None:
        self.io.set_wheel_linear_velocity_target(
            wheel_linear_velocity_target / WHEEL_RADIUS
        )

    def reset(self) -> None:
        self.set_swerve_angle(self.swerve_encoder_angle)

    @property
    def position(self) -> SwerveModulePosition:
        return SwerveModulePosition(self.wheel_total_position, self.swerve_angle)

    @property
    def state(self) -> SwerveModuleVelocity:
        return SwerveModuleVelocity(self.wheel_linear_velocity, self.swerve_angle)

    def apply_state(self, state: SwerveModuleVelocity) -> None:
        state = state.optimize(self.swerve_angle)

        self.set_wheel_linear_velocity_target(state.velocity)
        if abs(state.velocity) >= MIN_WHEEL_LINEAR_VELOCITY:
            self.set_swerve_angle_target(state.angle)
