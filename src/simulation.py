from phoenix6.unmanaged import feed_enable
from pykit.logger import Logger
from wpilib import Field2d
from wpimath import Pose2d, Rotation2d, Transform2d

from constants.sim import SIM_DEFAULT_ROBOT_LOCATION
from robotstate import RobotState
from subsystems.drive.drivesubsystem import DriveSubsystem
from subsystems.drive.swervemoduleiotalonfx import SwerveModuleIOCTRE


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
        Logger.record_output("Sim/RobotPose", sim_pose)
        Logger.record_output("Sim/Field2d", self.field)

    def reset_pose(self, pose: Pose2d | None) -> None:
        if not self.active:
            return
        if pose is None:
            pose = SIM_DEFAULT_ROBOT_LOCATION
        self.drive_sim.reset_pose(pose)
        self.field.set_robot_pose(pose)
