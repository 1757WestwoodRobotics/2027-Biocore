from math import sqrt
from wpimath import (
    Pose2d,
    Rotation2d,
    SwerveDrive4Kinematics,
    SwerveModulePosition,
    TimeInterpolatablePose2dBuffer,
    Transform2d,
)


# shamelessly reimplemented from 6328
class OdometryObservation:
    """
    Represents an odometry measurement for the robot pose estimator.
    """

    def __init__(
        self,
        wheel_positions: tuple[
            SwerveModulePosition,
            SwerveModulePosition,
            SwerveModulePosition,
            SwerveModulePosition,
        ],
        gyro_angle: Rotation2d,
        timestamp: float,
    ) -> None:
        self.wheelPositions = wheel_positions
        self.gyroAngle = gyro_angle
        self.timestamp = timestamp


class VisionObservation:
    """
    Represents a vision measurement for the robot pose estimator.
    """

    def __init__(
        self,
        vision_pose: Pose2d,
        timestamp: float,
        std: list[float],
        tags_used: list[int],
    ) -> None:
        assert len(std) == 3
        self.visionPose = vision_pose
        self.timestamp = timestamp
        self.std = std
        self.tagsUsed = tags_used


class RobotPoseEstimator:
    """
    Estimates the robot pose using odometry and fixed-camera vision measurements.
    """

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
        self.gyroOffset = gyro
        self.lastWheelPositions = start_wheel_positions
        self.odometryPose = start_pose
        self.estimatedPose = start_pose

        self.odoStdDevs = odo_std_devs

        self.poseBuffer = TimeInterpolatablePose2dBuffer(2.0)

        self._lastMeasurementTime = 0.0

    @property
    def last_measurement_time(self) -> float:
        return self._lastMeasurementTime

    def add_odometry_measurement(self, measurement: OdometryObservation) -> None:
        """
        Adds an odometry measurement to the pose estimator.
        """
        last_odo_pose = self.odometryPose

        twist = self.kinematics.to_twist2d(
            self.lastWheelPositions, measurement.wheelPositions
        )
        self.odometryPose = self.odometryPose.transform_by(twist.exp())
        self.odometryPose = Pose2d(
            self.odometryPose.translation(), measurement.gyroAngle + self.gyroOffset
        )
        self.poseBuffer.add_sample(measurement.timestamp, self.odometryPose)
        final_twist = Transform2d(last_odo_pose, self.odometryPose).log()

        self.estimatedPose = self.estimatedPose.transform_by(final_twist.exp())

        self.lastWheelPositions = measurement.wheelPositions

    def add_vision_measurement(self, measurement: VisionObservation) -> None:
        """
        Adds a vision measurement to the pose estimator.
        """
        buf = self.poseBuffer.get_internal_buffer()
        if not buf or buf[-1][0] - 2.0 > measurement.timestamp:
            return

        sample = self.poseBuffer.sample(measurement.timestamp)
        if sample is None:
            return

        sample_to_odometry_transform = Transform2d(sample, self.odometryPose)
        odometry_to_sample_transform = Transform2d(self.odometryPose, sample)

        estimate_at_time = self.estimatedPose + odometry_to_sample_transform

        # new vision matrix
        r = [i * i for i in measurement.std]

        # Solve for closed form Kalman gain for continuous Kalman filter with A = 0
        # and C = I. See wpimath/algorithms.md.
        vision_k = [0.0, 0.0, 0.0]

        for i in range(3):
            std_dev = self.odoStdDevs[i]
            if std_dev == 0.0:
                vision_k[i] = 0.0
            else:
                vision_k[i] = std_dev / (std_dev + sqrt(std_dev * r[i]))

        transform = Transform2d(estimate_at_time, measurement.visionPose)
        k_times_transform = [
            vision_k[i] * k
            for i, k in enumerate(
                [transform.x, transform.y, transform.rotation().radians()]
            )
        ]

        scaled_transform = Transform2d(
            k_times_transform[0], k_times_transform[1], Rotation2d(k_times_transform[2])
        )

        self.estimatedPose = (
            estimate_at_time + scaled_transform + sample_to_odometry_transform
        )

        self._lastMeasurementTime = max(
            self._lastMeasurementTime, measurement.timestamp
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
        """
        Resets the pose estimator to a known pose.
        """
        self.gyroOffset = start_pose.rotation() - (
            self.odometryPose.rotation() - self.gyroOffset
        )
        self._lastMeasurementTime = 0.0
        self.estimatedPose = start_pose
        self.odometryPose = start_pose
        self.lastWheelPositions = start_wheel_positions
        self.poseBuffer.clear()
