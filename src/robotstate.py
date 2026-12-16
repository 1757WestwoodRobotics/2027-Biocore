from typing import Callable
from pykit.logger import Logger
from wpilib import RobotBase, RobotController
from wpimath import (
    ChassisVelocities,
    Pose2d,
    Rotation2d,
    SwerveDrive4Odometry,
    SwerveModulePosition,
)

from util.logtracer import LogTracer
from util.robotposeestimator import (
    OdometryObservation,
    RobotPoseEstimator,
    VisionObservation,
)
from constants import RobotModes, kRobotMode
from constants.auto import kAutoDistanceTolerance, kAutoRotationTolerance
from constants.drive import kDriveKinematics


class RobotState:
    headingOffset: Rotation2d = Rotation2d()
    robotHeading: Rotation2d = Rotation2d()

    modulePositions: tuple[
        SwerveModulePosition,
        SwerveModulePosition,
        SwerveModulePosition,
        SwerveModulePosition,
    ] = (
        SwerveModulePosition(),
        SwerveModulePosition(),
        SwerveModulePosition(),
        SwerveModulePosition(),
    )

    fieldEstimator: RobotPoseEstimator = RobotPoseEstimator(
        kDriveKinematics, Rotation2d(), modulePositions, Pose2d(), (0.1, 0.1, 0.1)
    )
    odometry: SwerveDrive4Odometry = SwerveDrive4Odometry(
        kDriveKinematics, Rotation2d(), modulePositions, Pose2d()
    )

    simResetPoseConsumers: list[Callable[[Pose2d], None]] = []
    simPoseReceiverConsumers: list[Callable[[], Pose2d]] = []

    robotFieldVelocity: ChassisVelocities = ChassisVelocities()

    targetAutonomousStartingLocation: Pose2d = Pose2d()

    brownoutFlag: bool = False

    @classmethod
    def set_autonomous_starting_location(cls, location: Pose2d) -> None:
        cls.targetAutonomousStartingLocation = location

    @classmethod
    def add_vision_measurement(cls, measurement: VisionObservation) -> None:
        cls.fieldEstimator.add_vision_measurement(measurement)

    @classmethod
    def periodic(
        cls,
        heading: Rotation2d,
        heading_timestamp: float,
        robot_yaw_velocity: float,
        field_relative_robot_velocity: ChassisVelocities,
        module_positions: tuple[
            SwerveModulePosition,
            SwerveModulePosition,
            SwerveModulePosition,
            SwerveModulePosition,
        ],
    ) -> None:
        LogTracer.reset_outer("RobotState")
        cls.robotHeading = heading
        cls.modulePositions = module_positions
        cls.odometry.update(heading, module_positions)

        cls.robotFieldVelocity = field_relative_robot_velocity
        LogTracer.record("OdometryUpdate")
        cls.fieldEstimator.add_odometry_measurement(
            OdometryObservation(module_positions, heading, heading_timestamp)
        )
        LogTracer.record("EstimatorUpdate")

        estimated_field_pose = cls.get_field_pose()
        Logger.record_output("Robot/Pose/Estimator/Pose", estimated_field_pose)
        Logger.record_output(
            "Robot/Pose/Estimator/LastVisionUpdate",
            cls.fieldEstimator.last_measurement_time,
        )
        Logger.record_output("Robot/Pose/OdometryPose", cls.odometry.get_pose())
        Logger.record_output("Robot/Heading", cls.robotHeading)
        Logger.record_output("Robot/HeadingVelocity", robot_yaw_velocity)
        Logger.record_output("Robot/Velocity", field_relative_robot_velocity)
        Logger.record_output("Robot/HeadingOffset", cls.headingOffset)

        auto_position_delta = (
            estimated_field_pose - cls.targetAutonomousStartingLocation
        )
        Logger.record_output("Auto/PositionOffset", auto_position_delta)
        Logger.record_output(
            "Auto/PositionCorrect",
            auto_position_delta.translation().norm() < kAutoDistanceTolerance,
        )
        Logger.record_output(
            "Auto/RotationCorrect",
            abs(auto_position_delta.rotation().radians()) < kAutoRotationTolerance,
        )
        Logger.record_output("Auto/StartingPose", cls.targetAutonomousStartingLocation)
        LogTracer.record("Logging")

        if kRobotMode == RobotModes.SIMULATION and not Logger.is_replay():
            Logger.record_output("Robot/SimPose", cls.get_sim_pose())

        cls.brownoutFlag = (
            cls.brownoutFlag
            or RobotController.get_battery_voltage()
            < 7.0  # brownout threshold is around 6.5V, add some buffer
        )

        LogTracer.record_total()

    @classmethod
    def get_field_pose(cls) -> Pose2d:
        return cls.fieldEstimator.estimatedPose

    @classmethod
    def get_rotation(cls) -> Rotation2d:
        return cls.get_field_pose().rotation()

    @classmethod
    def reset_gyro(cls, rotation: Rotation2d = Rotation2d()) -> None:
        cls.headingOffset = cls.robotHeading - rotation
        odo_pose = cls.odometry.get_pose()
        cls.odometry.reset_position(
            cls.robotHeading,
            cls.modulePositions,
            Pose2d(odo_pose.x, odo_pose.y, rotation),
        )
        field_pose = cls.fieldEstimator.estimatedPose
        cls.fieldEstimator.reset_position(
            cls.robotHeading,
            cls.modulePositions,
            Pose2d(field_pose.x, field_pose.y, rotation),
        )

        if RobotBase.is_simulation() and not Logger.is_replay():
            cls.reset_sim_pose(Pose2d(cls.get_sim_pose().translation(), rotation))

    @classmethod
    def reset_pose(cls, pose: Pose2d = Pose2d()) -> None:
        cls.headingOffset = cls.robotHeading - pose.rotation()
        cls.odometry.reset_position(cls.robotHeading, cls.modulePositions, pose)
        cls.fieldEstimator.reset_position(cls.robotHeading, cls.modulePositions, pose)

        if RobotBase.is_simulation() and not Logger.is_replay():
            cls.reset_sim_pose(pose)

    @classmethod
    def reset_sim_pose(cls, pose: Pose2d) -> None:
        if len(cls.simResetPoseConsumers) > 0:
            for consumer in cls.simResetPoseConsumers:
                consumer(pose)
            return
        print("This is not supposed to happen (reset)")

    @classmethod
    def register_sim_pose_reset_consumer(
        cls, consumer: Callable[[Pose2d], None]
    ) -> None:
        cls.simResetPoseConsumers.append(consumer)

    @classmethod
    def get_sim_pose(cls) -> Pose2d:
        if len(cls.simPoseReceiverConsumers) == 1:
            return cls.simPoseReceiverConsumers[0]()
        print("This is not supposed to happen (get)")
        return cls.get_field_pose()

    @classmethod
    def register_sim_pose_receiver_consumer(
        cls, consumer: Callable[[], Pose2d]
    ) -> None:
        cls.simPoseReceiverConsumers.append(consumer)
