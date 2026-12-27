from collections.abc import Callable

from phoenix6.unmanaged import feed_enable
from pykit.logger import Logger
from wpilib import Field2d
from wpilib.simulation import DCMotorSim, SystemcoreSim
from wpimath import LinearFilter, Pose2d, Rotation2d, Transform2d

from constants.sim import SIM_DEFAULT_ROBOT_LOCATION
from robotstate import RobotState
from subsystems.drive.drivesubsystem import DriveSubsystem
from subsystems.drive.swervemoduleiotalonfx import SwerveModuleIOCTRE
from util.convenientmath import clamp


class SimulatedBattery:
    _nominal_voltage: float = 13.5
    _voltage: float = _nominal_voltage
    _resistance: float = 0.018
    _current_filter = LinearFilter.moving_average(10)
    _electrical_appliances: list[Callable[[], float]] = []

    @classmethod
    def add_electrical_appliance(cls, current_supplier: Callable[[], float]) -> None:
        """Register a callable returning instantaneous supply current in amps."""
        cls._electrical_appliances.append(current_supplier)

    @classmethod
    def add_motor(cls, motor_sim: DCMotorSim) -> None:
        """Register a `DCMotorSim` to contribute to battery voltage sag."""
        cls.add_electrical_appliance(motor_sim.get_supply_current)

    @classmethod
    def simulate(cls) -> None:
        """Update the battery voltage based on total current draw."""
        total_current = sum(
            max(0.0, abs(supplier())) for supplier in cls._electrical_appliances
        )
        total_current = cls._current_filter.calculate(total_current)

        sagged_voltage = cls._nominal_voltage - total_current * cls._resistance
        cls._voltage = max(6.0, sagged_voltage)

        SystemcoreSim.set_vin_voltage(cls._voltage)

    @classmethod
    def current_draw(cls) -> float:
        """Return the total current draw in amps."""
        return sum(max(0.0, abs(supplier())) for supplier in cls._electrical_appliances)

    @classmethod
    def get_voltage(cls) -> float:
        """Return the current battery voltage."""
        return cls._voltage

    @classmethod
    def clamp_voltage(cls, voltage: float) -> float:
        """clamps a voltage to the current battery voltage"""
        return clamp(voltage, -cls._voltage, cls._voltage)


class SwerveDriveSim:
    """Kinematic swerve pose integrator for simulation."""

    def __init__(self, drive_subsystem: DriveSubsystem) -> None:
        self.drive_subsystem = drive_subsystem
        self.pose: Pose2d = SIM_DEFAULT_ROBOT_LOCATION

    def reset_pose(self, pose: Pose2d) -> None:
        self.pose = pose

    def get_pose(self) -> Pose2d:
        return self.pose

    @property
    def heading(self) -> Rotation2d:
        return self.pose.rotation()

    def update(self, dt: float) -> None:
        chassis_speed = self.drive_subsystem.get_robot_relative_speeds()
        delta = Transform2d(
            chassis_speed.vx * dt,
            chassis_speed.vy * dt,
            Rotation2d(chassis_speed.omega * dt),
        )
        self.pose = self.pose + delta


class SimulationManager:
    """Manages robot simulation state outside of `robot.py`."""

    def __init__(self, drive: DriveSubsystem) -> None:
        if not isinstance(drive.front_left_module.io, SwerveModuleIOCTRE):
            self.active = False
            print("[Sim] WARNING: Not simulating (drive IO is not SwerveModuleIOCTRE)")
            return

        self.active = True
        print("[Sim] beginning simulation")
        self.drive_sim = SwerveDriveSim(drive)
        self.field = Field2d()

        RobotState.sim_reset_pose_consumers.clear()
        RobotState.sim_pose_receiver_consumers.clear()
        RobotState.register_sim_pose_reset_consumer(self.drive_sim.reset_pose)
        RobotState.register_sim_pose_receiver_consumer(self.drive_sim.get_pose)

    def update(self, dt: float) -> None:
        if not self.active:
            return
        feed_enable(dt)
        self.drive_sim.update(dt)
        sim_pose = self.drive_sim.get_pose()
        self.field.set_robot_pose(sim_pose)
        SimulatedBattery.simulate()
        Logger.record_output("Sim/RobotPose", sim_pose)
        Logger.record_output("Sim/Field2d", self.field)
        Logger.record_output("Sim/BatteryVoltage", SimulatedBattery.get_voltage())
        Logger.record_output("Sim/CurrentDraw", SimulatedBattery.current_draw())

    def reset_pose(self, pose: Pose2d | None) -> None:
        if not self.active:
            return
        if pose is None:
            pose = SIM_DEFAULT_ROBOT_LOCATION
        self.drive_sim.reset_pose(pose)
        self.field.set_robot_pose(pose)
