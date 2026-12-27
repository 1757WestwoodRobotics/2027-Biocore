import math

from wpilib import RobotController
from wpilib.simulation import DCMotorSim
from wpimath import DCMotor, Models

from constants import ROBOT_UPDATE_PERIOD
from constants.drive import SwerveModuleConfig
from constants.sim import SIM_MOTOR_RESISTANCE
from simulation import SimulatedBattery
from subsystems.drive.swervemoduleio import SwerveModuleIO
from subsystems.drive.swervemoduleiotalonfx import SwerveModuleIOCTRE
from util.convenientmath import clamp


class SwerveModuleIOSim(SwerveModuleIOCTRE):
    """WPILib `DCMotorSim`-backed swerve module IO for simulation."""

    def __init__(self, name: str, config: SwerveModuleConfig) -> None:
        super().__init__(name, config)

        self.drive_motor_model = DCMotor.kraken_x60(1)
        self.steer_motor_model = DCMotor.falcon500(1)

        self.drive_sim = DCMotorSim(
            Models.angular_position_from_physical_constants(
                self.drive_motor_model, 0.025, config.drive_gearing
            ),
            self.drive_motor_model,
        )
        SimulatedBattery.add_motor(self.drive_sim)
        self.steer_sim = DCMotorSim(
            Models.angular_position_from_physical_constants(
                self.steer_motor_model, 0.004, config.steer_gearing
            ),
            self.steer_motor_model,
        )
        SimulatedBattery.add_motor(self.steer_sim)

        self.wheel_motor_sim, self.steer_motor_sim, self.steer_encoder_sim = (
            self.get_simulator()
        )

    def update_inputs(self, inputs: SwerveModuleIO.SwerveModuleIOInputs) -> None:
        wheel_sim = self.wheel_motor_sim()
        steer_sim = self.steer_motor_sim()
        encoder_sim = self.steer_encoder_sim()
        sim_voltage = RobotController.get_battery_voltage()

        self.drive_sim.set_input_voltage(
            SimulatedBattery.clamp_voltage(wheel_sim.motor_voltage)
        )
        self.steer_sim.set_input_voltage(
            SimulatedBattery.clamp_voltage(steer_sim.motor_voltage)
        )
        self.drive_sim.update(ROBOT_UPDATE_PERIOD)
        self.steer_sim.update(ROBOT_UPDATE_PERIOD)

        wheel_sim.set_raw_rotor_position(
            self.drive_sim.get_angular_position_rotations() * self.config.drive_gearing
        )
        wheel_sim.set_rotor_velocity(
            self.drive_sim.get_angular_velocity() / math.tau * self.config.drive_gearing
        )
        wheel_sim.set_supply_voltage(
            clamp(
                sim_voltage - wheel_sim.supply_current * SIM_MOTOR_RESISTANCE,
                0,
                sim_voltage,
            )
        )

        steer_sim.set_raw_rotor_position(
            self.steer_sim.get_angular_position_rotations() * self.config.steer_gearing
        )
        steer_sim.set_rotor_velocity(
            self.steer_sim.get_angular_velocity() / math.tau * self.config.steer_gearing
        )
        steer_sim.set_supply_voltage(
            clamp(
                sim_voltage - steer_sim.supply_current * SIM_MOTOR_RESISTANCE,
                0,
                sim_voltage,
            )
        )

        encoder_sim.set_raw_position(
            -self.steer_sim.get_angular_position_rotations() + self.encoder_offset
        )
        encoder_sim.set_velocity(-self.steer_sim.get_angular_velocity() / math.tau)

        super().update_inputs(inputs)
