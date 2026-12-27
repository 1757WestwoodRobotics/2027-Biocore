from collections.abc import Callable
import math

from phoenix6 import BaseStatusSignal
from phoenix6.configs import CANcoderConfiguration, TalonFXConfiguration
from phoenix6.configs.talon_fx_configs import (
    InvertedValue,
    NeutralModeValue,
    Slot0Configs,
    StaticFeedforwardSignValue,
)
from phoenix6.controls import MotionMagicVoltage, VelocityTorqueCurrentFOC
from phoenix6.hardware.cancoder import CANcoder
from phoenix6.hardware.talon_fx import TalonFX
from phoenix6.sim.cancoder_sim_state import CANcoderSimState
from phoenix6.sim.talon_fx_sim_state import TalonFXSimState
from pykit.logger import Logger
from wpimath import Rotation2d

from constants import (
    ROBOT_DIAGNOSTIC_UPDATE_FREQUENCY,
    ROBOT_UPDATE_FREQUENCY,
    ROBOT_UPDATE_PERIOD,
)
from constants.drive import (
    DRIVE_CURRENT_LIMIT,
    DRIVE_PID,
    STEER_CURRENT_LIMIT,
    STEER_PID,
    SwerveModuleConfig,
)
from subsystems.drive.swervemoduleio import SwerveModuleIO
from util import phoenixutil


class SwerveModuleIOCTRE(SwerveModuleIO):
    """CTRE TalonFX + CANcoder hardware implementation of `SwerveModuleIO`."""

    # pylint: disable-next=too-many-instance-attributes, too-many-statements
    def __init__(self, name: str, config: SwerveModuleConfig) -> None:
        super().__init__(name)
        print(f"Initializing swerve module: {self.name}")
        self.name = name
        self.config = config
        self._angle_target_key = f"Drive/{name}/AngleTarget"
        self._drive_target_key = f"Drive/{name}/DriveTarget"
        self.encoder_offset = config.encoder_offset
        self.drive_motor = TalonFX(config.drive_motor_id, config.canbus)
        self.steer_motor = TalonFX(config.steer_motor_id, config.canbus)
        self.swerve_encoder = CANcoder(config.encoder_id, config.canbus)
        self.steer_request = MotionMagicVoltage(0)
        self.drive_request = VelocityTorqueCurrentFOC(0)

        drive_config = TalonFXConfiguration()
        drive_config.motor_output.neutral_mode = NeutralModeValue.BRAKE
        drive_config.slot0 = (
            Slot0Configs()
            .with_k_p(DRIVE_PID.p)
            .with_k_i(DRIVE_PID.i)
            .with_k_d(DRIVE_PID.d)
            .with_k_v(DRIVE_PID.v)
        )
        drive_config.feedback.sensor_to_mechanism_ratio = config.drive_gearing
        drive_config.current_limits = DRIVE_CURRENT_LIMIT
        drive_config.motor_output.inverted = (
            InvertedValue.COUNTER_CLOCKWISE_POSITIVE
            if config.drive_inverted
            else InvertedValue.CLOCKWISE_POSITIVE
        )
        phoenixutil.try_until_ok(
            5,
            lambda: self.drive_motor.configurator.apply(drive_config, 0.25),
            f"{name} drive config",
        )
        phoenixutil.try_until_ok(
            5, lambda: self.drive_motor.set_position(0, 0.25), f"{name} drive zero"
        )

        steer_config = TalonFXConfiguration()
        steer_config.motor_output.neutral_mode = NeutralModeValue.COAST
        steer_config.slot0 = (
            Slot0Configs()
            .with_k_p(STEER_PID.p)
            .with_k_i(STEER_PID.i)
            .with_k_d(STEER_PID.d)
            .with_k_v(STEER_PID.v)
            .with_k_s(STEER_PID.s)
            .with_k_a(0)
            .with_static_feedforward_sign(
                StaticFeedforwardSignValue.USE_CLOSED_LOOP_SIGN
            )
        )
        steer_config.torque_current.peak_forward_torque_current = 40
        steer_config.torque_current.peak_reverse_torque_current = 40
        steer_config.motion_magic.motion_magic_cruise_velocity = (
            100 / config.steer_gearing
        )
        steer_config.motion_magic.motion_magic_acceleration = (
            steer_config.motion_magic.motion_magic_cruise_velocity / 0.1
        )
        steer_config.motion_magic.motion_magic_expo_k_v = 0.12 * config.steer_gearing
        steer_config.motion_magic.motion_magic_expo_k_a = 0.1
        steer_config.closed_loop_ramps.torque_closed_loop_ramp_period = (
            ROBOT_UPDATE_PERIOD
        )
        steer_config.feedback.sensor_to_mechanism_ratio = config.steer_gearing
        steer_config.closed_loop_general.continuous_wrap = True
        steer_config.current_limits = STEER_CURRENT_LIMIT
        steer_config.motor_output.inverted = (
            InvertedValue.COUNTER_CLOCKWISE_POSITIVE
            if config.steer_inverted
            else InvertedValue.CLOCKWISE_POSITIVE
        )
        phoenixutil.try_until_ok(
            5,
            lambda: self.steer_motor.configurator.apply(steer_config, 0.25),
            f"{name} steer config",
        )

        cancoder_config = CANcoderConfiguration()
        cancoder_config.magnet_sensor.magnet_offset = -config.encoder_offset
        cancoder_config.magnet_sensor.absolute_sensor_discontinuity_point = 0.5
        phoenixutil.try_until_ok(
            5,
            lambda: self.swerve_encoder.configurator.apply(cancoder_config, 0.25),
            f"{name} CANcoder config",
        )
        phoenixutil.try_until_ok(
            5,
            lambda: self.steer_motor.set_position(
                self.swerve_encoder.get_position().value, 0.25
            ),
            f"{name} steer seed position",
        )

        self.drive_position = self.drive_motor.get_position()
        self.drive_velocity = self.drive_motor.get_velocity()
        self.drive_applied = self.drive_motor.get_motor_voltage()
        self.drive_supply_current = self.drive_motor.get_supply_current()
        self.drive_torque_current = self.drive_motor.get_torque_current()

        self.steer_position = self.steer_motor.get_position()
        self.steer_velocity = self.steer_motor.get_velocity()
        self.steer_applied = self.steer_motor.get_motor_voltage()
        self.steer_supply_current = self.steer_motor.get_supply_current()
        self.steer_torque_current = self.steer_motor.get_torque_current()

        self.steer_absolute_position = self.swerve_encoder.get_absolute_position()

        BaseStatusSignal.set_update_frequency_for_all(
            ROBOT_UPDATE_FREQUENCY,
            self.drive_position,
            self.drive_velocity,
            self.steer_position,
            self.steer_velocity,
            self.steer_absolute_position,
        )
        BaseStatusSignal.set_update_frequency_for_all(
            ROBOT_DIAGNOSTIC_UPDATE_FREQUENCY,
            self.drive_applied,
            self.drive_supply_current,
            self.drive_torque_current,
            self.steer_applied,
            self.steer_supply_current,
            self.steer_torque_current,
        )

        phoenixutil.register_signals(
            config.canbus,
            self.drive_position,
            self.drive_velocity,
            self.drive_applied,
            self.drive_supply_current,
            self.drive_torque_current,
            self.steer_position,
            self.steer_velocity,
            self.steer_applied,
            self.steer_supply_current,
            self.steer_torque_current,
            self.steer_absolute_position,
        )

        self.drive_motor.optimize_bus_utilization()
        self.steer_motor.optimize_bus_utilization()
        self.swerve_encoder.optimize_bus_utilization()
        print("... Done")

    def set_swerve_angle(self, swerve_angle: Rotation2d) -> None:
        self.steer_motor.set_position(swerve_angle.radians() / math.tau)

    def set_swerve_angle_target(self, swerve_angle_target: Rotation2d) -> None:
        target_rotations = swerve_angle_target.radians() / math.tau
        Logger.record_output(self._angle_target_key, target_rotations)
        self.steer_motor.set_control(self.steer_request.with_position(target_rotations))

    def set_wheel_linear_velocity_target(
        self, wheel_linear_velocity_target: float
    ) -> None:
        target_rps = wheel_linear_velocity_target / math.tau
        Logger.record_output(self._drive_target_key, target_rps)
        self.drive_motor.set_control(self.drive_request.with_velocity(target_rps))

    def get_simulator(
        self,
    ) -> tuple[
        Callable[[], TalonFXSimState],
        Callable[[], TalonFXSimState],
        Callable[[], CANcoderSimState],
    ]:
        return (
            lambda: self.drive_motor.sim_state,
            lambda: self.steer_motor.sim_state,
            lambda: self.swerve_encoder.sim_state,
        )

    def update_inputs(self, inputs: SwerveModuleIO.SwerveModuleIOInputs) -> None:
        inputs.driveconnected = BaseStatusSignal.is_all_good(
            self.drive_position,
            self.drive_velocity,
            self.drive_applied,
            self.drive_supply_current,
            self.drive_torque_current,
        )
        inputs.steerconnected = BaseStatusSignal.is_all_good(
            self.steer_position,
            self.steer_velocity,
            self.steer_applied,
            self.steer_supply_current,
            self.steer_torque_current,
        )
        inputs.encoderconnected = BaseStatusSignal.is_all_good(
            self.steer_absolute_position
        )

        inputs.drive_position = self.drive_position.value * math.tau
        inputs.drive_velocity = self.drive_velocity.value * math.tau
        inputs.drive_applied = self.drive_applied.value
        inputs.drive_supply_current = self.drive_supply_current.value
        inputs.drive_torque_current = self.drive_torque_current.value

        inputs.turn_position = self.steer_position.value * math.tau
        inputs.turn_velocity = self.steer_velocity.value * math.tau
        inputs.turn_applied = self.steer_applied.value
        inputs.turn_supply_current = self.steer_supply_current.value
        inputs.turn_torque_current = self.steer_torque_current.value

        inputs.turn_absolute_position = self.steer_absolute_position.value * math.tau
