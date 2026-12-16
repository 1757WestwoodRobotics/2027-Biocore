from dataclasses import dataclass
from math import sqrt

from wpimath import (
    Pose2d,
    Rotation2d,
    SwerveDrive4Kinematics,
    SwerveModulePosition,
    TimeInterpolatablePose2dBuffer,
    Transform2d,
)


@dataclass(frozen=True, slots=True)
class OdometryObservation:
    """Odometry sample consumed by `RobotPoseEstimator`."""

    wheel_positions: tuple[
        SwerveModulePosition,
        SwerveModulePosition,
        SwerveModulePosition,
        SwerveModulePosition,
    ]
    gyro_angle: Rotation2d
    timestamp: float


@dataclass(frozen=True, slots=True)
class VisionObservation:
    """Fixed-camera vision measurement consumed by `RobotPoseEstimator`."""

    vision_pose: Pose2d
    timestamp: float
    std: list[float]
    tags_used: list[int]

    def __post_init__(self) -> None:
        if len(self.std) != 3:
            raise ValueError(f"Expected 3 std dev values, got {len(self.std)}")


class RobotPoseEstimator:
    """Estimates the robot pose using odometry and fixed-camera vision measurements."""

    # pylint:disable-next=too-many-arguments, too-many-positional-arguments
    def __init__(
        self,
        kinematics: SwerveDrive4Kinematics,
        gyro: Rotation2d,
        start_wheel_positions: tuple[
            SwerveModulePosition,
            SwerveModulePosition,
            SwerveModulePosition,
            SwerveModulePosition,
        ],
        start_pose: Pose2d,
        odo_std_devs: tuple[float, float, float],
    ) -> None:
        self.kinematics = kinematics
        self.gyro_offset = gyro
        self.last_wheel_positions = start_wheel_positions
        self.odometry_pose = start_pose
        self.estimated_pose = start_pose
        self.odo_std_devs = odo_std_devs
        self.pose_buffer = TimeInterpolatablePose2dBuffer(2.0)
        self._last_measurement_time = 0.0

    @property
    def last_measurement_time(self) -> float:
        return self._last_measurement_time

    def add_odometry_measurement(self, measurement: OdometryObservation) -> None:
        """Fuse a drivetrain odometry sample into the pose estimate."""
        last_odo_pose = self.odometry_pose

        twist = self.kinematics.to_twist2d(
            self.last_wheel_positions, measurement.wheel_positions
        )
        self.odometry_pose = self.odometry_pose.transform_by(twist.exp())
        self.odometry_pose = Pose2d(
            self.odometry_pose.translation(),
            measurement.gyro_angle + self.gyro_offset,
        )
        self.pose_buffer.add_sample(measurement.timestamp, self.odometry_pose)
        final_twist = Transform2d(last_odo_pose, self.odometry_pose).log()

        self.estimated_pose = self.estimated_pose.transform_by(final_twist.exp())
        self.last_wheel_positions = measurement.wheel_positions

    def add_vision_measurement(self, measurement: VisionObservation) -> None:
        """Fuse a vision pose measurement using Kalman gain weighting."""
        buf = self.pose_buffer.get_internal_buffer()
        if not buf or buf[-1][0] - 2.0 > measurement.timestamp:
            return

        sample = self.pose_buffer.sample(measurement.timestamp)
        if sample is None:
            return

        sample_to_odometry = Transform2d(sample, self.odometry_pose)
        odometry_to_sample = Transform2d(self.odometry_pose, sample)
        estimate_at_time = self.estimated_pose + odometry_to_sample

        variances = [s * s for s in measurement.std]
        vision_k = [
            0.0 if std_dev == 0.0 else std_dev / (std_dev + sqrt(std_dev * var))
            for std_dev, var in zip(self.odo_std_devs, variances)
        ]

        transform = Transform2d(estimate_at_time, measurement.vision_pose)
        components = (transform.x, transform.y, transform.rotation().radians())
        scaled = [k * c for k, c in zip(vision_k, components)]
        scaled_transform = Transform2d(scaled[0], scaled[1], Rotation2d(scaled[2]))

        self.estimated_pose = estimate_at_time + scaled_transform + sample_to_odometry
        self._last_measurement_time = max(
            self._last_measurement_time, measurement.timestamp
        )

    def reset_position(
        self,
        _gyro: Rotation2d,
        start_wheel_positions: tuple[
            SwerveModulePosition,
            SwerveModulePosition,
            SwerveModulePosition,
            SwerveModulePosition,
        ],
        start_pose: Pose2d,
    ) -> None:
        """Reset the pose estimator to a known pose."""
        self.gyro_offset = start_pose.rotation() - (
            self.odometry_pose.rotation() - self.gyro_offset
        )
        self._last_measurement_time = 0.0
        self.estimated_pose = start_pose
        self.odometry_pose = start_pose
        self.last_wheel_positions = start_wheel_positions
        self.pose_buffer.clear()
