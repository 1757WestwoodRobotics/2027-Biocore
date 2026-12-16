from collections.abc import Callable

from pykit.logger import Logger
from wpilib import RobotBase, RobotController
from wpimath import (
    ChassisVelocities,
    Pose2d,
    Rotation2d,
    SwerveDrive4Odometry,
    SwerveModulePosition,
)

from constants import ROBOT_MODE, RobotMode
from constants.auto import AUTO_DISTANCE_TOLERANCE, AUTO_ROTATION_TOLERANCE
from constants.drive import DRIVE_KINEMATICS
from util import logtracer
from util.robotposeestimator import (
    OdometryObservation,
    RobotPoseEstimator,
    VisionObservation,
)


class RobotState:
    """Shared robot pose, odometry, velocity, and simulation pose state."""

    heading_offset: Rotation2d = Rotation2d()
    robot_heading: Rotation2d = Rotation2d()

    module_positions: tuple[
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

    field_estimator: RobotPoseEstimator = RobotPoseEstimator(
        DRIVE_KINEMATICS, Rotation2d(), module_positions, Pose2d(), (0.1, 0.1, 0.1)
    )
    odometry: SwerveDrive4Odometry = SwerveDrive4Odometry(
        DRIVE_KINEMATICS, Rotation2d(), module_positions, Pose2d()
    )

    sim_reset_pose_consumers: list[Callable[[Pose2d], None]] = []
    sim_pose_receiver_consumers: list[Callable[[], Pose2d]] = []

    robot_field_velocity: ChassisVelocities = ChassisVelocities()
    target_autonomous_starting_location: Pose2d = Pose2d()
    brownout_flag: bool = False

    @classmethod
    def set_autonomous_starting_location(cls, location: Pose2d) -> None:
        cls.target_autonomous_starting_location = location

    @classmethod
    def add_vision_measurement(cls, measurement: VisionObservation) -> None:
        cls.field_estimator.add_vision_measurement(measurement)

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
        with logtracer.trace("RobotState"):
            cls.robot_heading = heading
            cls.module_positions = module_positions
            cls.odometry.update(heading, module_positions)

            cls.robot_field_velocity = field_relative_robot_velocity
            logtracer.record("OdometryUpdate")
            cls.field_estimator.add_odometry_measurement(
                OdometryObservation(module_positions, heading, heading_timestamp)
            )
            logtracer.record("EstimatorUpdate")

            estimated_field_pose = cls.get_field_pose()
            Logger.record_output("Robot/Pose/Estimator/Pose", estimated_field_pose)
            Logger.record_output(
                "Robot/Pose/Estimator/LastVisionUpdate",
                cls.field_estimator.last_measurement_time,
            )
            Logger.record_output("Robot/Pose/OdometryPose", cls.odometry.get_pose())
            Logger.record_output("Robot/Heading", cls.robot_heading)
            Logger.record_output("Robot/HeadingVelocity", robot_yaw_velocity)
            Logger.record_output("Robot/Velocity", field_relative_robot_velocity)
            Logger.record_output("Robot/HeadingOffset", cls.heading_offset)

            auto_delta = estimated_field_pose - cls.target_autonomous_starting_location
            Logger.record_output("Auto/PositionOffset", auto_delta)
            Logger.record_output(
                "Auto/PositionCorrect",
                auto_delta.translation().norm() < AUTO_DISTANCE_TOLERANCE,
            )
            Logger.record_output(
                "Auto/RotationCorrect",
                abs(auto_delta.rotation().radians()) < AUTO_ROTATION_TOLERANCE,
            )
            Logger.record_output(
                "Auto/StartingPose", cls.target_autonomous_starting_location
            )
            logtracer.record("Logging")

            if ROBOT_MODE == RobotMode.SIMULATION and not Logger.is_replay():
                Logger.record_output("Robot/SimPose", cls.get_sim_pose())

            cls.brownout_flag = (
                cls.brownout_flag or RobotController.get_battery_voltage() < 7.0
            )

    @classmethod
    def get_field_pose(cls) -> Pose2d:
        return cls.field_estimator.estimated_pose

    @classmethod
    def get_rotation(cls) -> Rotation2d:
        return cls.get_field_pose().rotation()

    @classmethod
    def reset_gyro(cls, rotation: Rotation2d = Rotation2d()) -> None:
        cls.heading_offset = cls.robot_heading - rotation
        odo_pose = cls.odometry.get_pose()
        cls.odometry.reset_position(
            cls.robot_heading,
            cls.module_positions,
            Pose2d(odo_pose.x, odo_pose.y, rotation),
        )
        field_pose = cls.field_estimator.estimated_pose
        cls.field_estimator.reset_position(
            cls.robot_heading,
            cls.module_positions,
            Pose2d(field_pose.x, field_pose.y, rotation),
        )

        if RobotBase.is_simulation() and not Logger.is_replay():
            cls.reset_sim_pose(Pose2d(cls.get_sim_pose().translation(), rotation))

    @classmethod
    def reset_pose(cls, pose: Pose2d = Pose2d()) -> None:
        cls.heading_offset = cls.robot_heading - pose.rotation()
        cls.odometry.reset_position(cls.robot_heading, cls.module_positions, pose)
        cls.field_estimator.reset_position(
            cls.robot_heading, cls.module_positions, pose
        )

        if RobotBase.is_simulation() and not Logger.is_replay():
            cls.reset_sim_pose(pose)

    @classmethod
    def reset_sim_pose(cls, pose: Pose2d) -> None:
        if not cls.sim_reset_pose_consumers:
            print("This is not supposed to happen (reset)")
            return
        for consumer in cls.sim_reset_pose_consumers:
            consumer(pose)

    @classmethod
    def register_sim_pose_reset_consumer(
        cls, consumer: Callable[[Pose2d], None]
    ) -> None:
        cls.sim_reset_pose_consumers.append(consumer)

    @classmethod
    def get_sim_pose(cls) -> Pose2d:
        if len(cls.sim_pose_receiver_consumers) == 1:
            return cls.sim_pose_receiver_consumers[0]()
        print("This is not supposed to happen (get)")
        return cls.get_field_pose()

    @classmethod
    def register_sim_pose_receiver_consumer(
        cls, consumer: Callable[[], Pose2d]
    ) -> None:
        cls.sim_pose_receiver_consumers.append(consumer)
