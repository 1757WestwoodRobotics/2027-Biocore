from wpilib import RobotController
from wpilib.simulation import DCMotorSim
from wpimath import DCMotor, Models
from subsystems.drive.swervemoduleiotalonfx import SwerveModuleIOCTRE
from subsystems.drive.swervemoduleio import SwerveModuleConfigParams, SwerveModuleIO

from constants.math import kRadiansPerRevolution
from constants.sim import kSimMotorResistance
from constants import kRobotUpdatePeriod
from util.convenientmath import clamp


class SwerveModuleIOSim(SwerveModuleIOCTRE):
    def __init__(self, name: str, config: SwerveModuleConfigParams) -> None:
        super().__init__(name, config)

        self.driveMotorModel = DCMotor.kraken_x60(1)
        self.steerMotorModel = DCMotor.falcon500(1)

        self.driveSim = DCMotorSim(
            Models.angular_position_from_physical_constants(
                self.driveMotorModel, 0.025, config.driveGearing
            ),
            self.driveMotorModel,
        )
        self.steerSim = DCMotorSim(
            Models.angular_position_from_physical_constants(
                self.steerMotorModel, 0.004, config.steerGearing
            ),
            self.steerMotorModel,
        )

        self.wheelMotorSim, self.steerMotorSim, self.steerEncoderSim = (
            self.get_simulator()
        )

    def update_inputs(self, inputs: SwerveModuleIO.SwerveModuleIOInputs) -> None:
        wheel_sim = self.wheelMotorSim()
        steer_sim = self.steerMotorSim()
        encoder_sim = self.steerEncoderSim()

        sim_voltage = RobotController.get_battery_voltage()

        self.driveSim.set_input_voltage(clamp(wheel_sim.motor_voltage, -12, 12))
        self.steerSim.set_input_voltage(clamp(steer_sim.motor_voltage, -12, 12))
        self.driveSim.update(kRobotUpdatePeriod)
        self.steerSim.update(kRobotUpdatePeriod)

        wheel_sim.set_raw_rotor_position(
            self.driveSim.get_angular_position_rotations() * self.config.driveGearing
        )  # since the robot position is before mechanism ratio, we have to add the ratio ourselves
        wheel_sim.set_rotor_velocity(
            self.driveSim.get_angular_velocity()
            / kRadiansPerRevolution
            * self.config.driveGearing
        )
        wheel_sim.set_supply_voltage(
            clamp(
                sim_voltage - wheel_sim.supply_current * kSimMotorResistance,
                0,
                sim_voltage,
            )
        )

        steer_sim.set_raw_rotor_position(
            self.steerSim.get_angular_position_rotations() * self.config.steerGearing
        )
        steer_sim.set_rotor_velocity(
            self.steerSim.get_angular_velocity()
            / kRadiansPerRevolution
            * self.config.steerGearing
        )
        steer_sim.set_supply_voltage(
            clamp(
                sim_voltage - steer_sim.supply_current * kSimMotorResistance,
                0,
                sim_voltage,
            )
        )

        encoder_sim.set_raw_position(
            -self.steerSim.get_angular_position_rotations() + self.encoderOffset
        )
        encoder_sim.set_velocity(
            -self.steerSim.get_angular_velocity() / kRadiansPerRevolution
        )

        super().update_inputs(inputs)
