from pykit.logger import Logger
from wpimath import Rotation2d, SwerveModulePosition, SwerveModuleVelocity

from subsystems.drive.swervemoduleio import SwerveModuleIO

from constants.drive import kMinWheelLinearVelocity, kWheelRadius
from util.logtracer import LogTracer


class SwerveModule:
    def __init__(self, name: str, io: SwerveModuleIO) -> None:
        self.name = name
        self.io = io
        self.inputs = SwerveModuleIO.SwerveModuleIOInputs()
        self.prevPosition = SwerveModulePosition()

    def periodic(self) -> None:
        LogTracer.reset_outer("SwerveModule/" + self.name)
        self.prevPosition = self.get_position()
        LogTracer.record("GetPosition")
        self.io.update_inputs(self.inputs)
        LogTracer.record("UpdateInputs")
        Logger.process_inputs("Drive/Module" + self.name, self.inputs)
        LogTracer.record("ProcessInputs")
        LogTracer.record_total()

    def get_swerve_angle(self) -> Rotation2d:
        return Rotation2d(self.inputs.turn_position)

    def set_swerve_angle(self, swerve_angle: Rotation2d) -> None:
        self.io.set_swerve_angle(swerve_angle)

    def get_swerve_encoder_angle(self) -> Rotation2d:
        return Rotation2d(self.inputs.turn_absolute_position)

    def set_swerve_angle_target(self, swerve_angle_target: Rotation2d) -> None:
        self.io.set_swerve_angle_target(swerve_angle_target)

    def get_wheel_linear_velocity(self) -> float:
        return self.inputs.drive_velocity * kWheelRadius

    def get_wheel_total_position(self) -> float:
        return self.inputs.drive_position * kWheelRadius

    def set_wheel_linear_velocity_target(
        self, wheel_linear_velocity_target: float
    ) -> None:
        self.io.set_wheel_linear_velocity_target(
            wheel_linear_velocity_target / kWheelRadius
        )

    def reset(self) -> None:
        self.set_swerve_angle(self.get_swerve_encoder_angle())

    def get_position(self) -> SwerveModulePosition:
        return SwerveModulePosition(
            self.get_wheel_total_position(), self.get_swerve_angle()
        )

    def get_state(self) -> SwerveModuleVelocity:
        return SwerveModuleVelocity(
            self.get_wheel_linear_velocity(),
            self.get_swerve_angle(),
        )

    def apply_state(self, state: SwerveModuleVelocity) -> None:
        state = state.optimize(self.get_swerve_angle())

        self.set_wheel_linear_velocity_target(state.velocity)
        if (
            abs(state.velocity) >= kMinWheelLinearVelocity
        ):  # prevent unneccisary movement for what would otherwise not move the robot
            self.set_swerve_angle_target(state.angle)
