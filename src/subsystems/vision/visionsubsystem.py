from collections.abc import Callable

from commands2 import Subsystem
from ntcore import NetworkTableInstance
from pykit.logger import Logger
from wpimath import Pose3d

from constants.field import FIELD, FIELD_LENGTH, FIELD_WIDTH
from constants.vision import (
    MAX_VISION_AMBIGUITY,
    MAX_VISION_Z_ERROR,
    THETA_STD_DEV_COEFF,
    XY_STD_DEV_COEFF,
)
from subsystems.vision.visionio import VisionSubsystemIO
from subsystems.vision.visioniolimelight import VisionSubsystemIOLimelight
from util import logtracer
from util.robotposeestimator import VisionObservation

# Number of April tags on the field — matches 32-bit uint32 bitmask
_MAX_TAG_ID = 32


def _decode_tag_mask(tags_mask: int) -> list[int]:
    observed_tags: list[int] = []
    while tags_mask:
        lsb = tags_mask & -tags_mask
        tag_id = lsb.bit_length()
        if tag_id <= _MAX_TAG_ID:
            observed_tags.append(tag_id)
        tags_mask ^= lsb
    return observed_tags


class VisionSubsystem(Subsystem):
    """Processes fixed-camera AprilTag observations into `RobotState` measurements."""

    def __init__(
        self,
        vision_consumer: Callable[[VisionObservation], None],
        io: list[VisionSubsystemIO],
    ) -> None:
        super().__init__()
        self.set_name(type(self).__name__)
        self.consumer = vision_consumer
        self.io = io
        self.inputs = [VisionSubsystemIO.VisionSubsystemIOInputs() for _ in io]

        self._tag_pose_cache: dict[int, Pose3d] = {
            tag_id: pose
            for tag_id in range(1, _MAX_TAG_ID + 1)
            if (pose := FIELD.get_tag_pose(tag_id)) is not None
        }
        self._field_length = FIELD_LENGTH
        self._field_width = FIELD_WIDTH
        self._has_limelight = any(
            isinstance(cam_io, VisionSubsystemIOLimelight) for cam_io in io
        )

    # pylint:disable-next=too-many-locals
    def periodic(self) -> None:
        with logtracer.trace("VisionSubsystem"):
            for idx, (cam_io, inp) in enumerate(zip(self.io, self.inputs)):
                cam_io.update_inputs(inp)
                Logger.process_inputs(f"Vision/Camera{idx}", inp)
            if self._has_limelight:
                NetworkTableInstance.get_default().flush()
            logtracer.record("All Cameras UpdateInputs")

            all_tag_poses: list[Pose3d] = []
            all_robot_poses: list[Pose3d] = []
            all_accepted: list[Pose3d] = []
            all_rejected: list[Pose3d] = []

            logtracer.reset()
            for idx, camera in enumerate(self.inputs):
                tag_poses = [
                    self._tag_pose_cache[tag_id]
                    for tag_id in camera.tag_ids
                    if tag_id in self._tag_pose_cache
                ]
                robot_poses: list[Pose3d] = []
                accepted: list[Pose3d] = []
                rejected: list[Pose3d] = []

                for observation in camera.pose_observations:
                    pose = observation.pose
                    reject_pose = (
                        observation.tag_count == 0
                        or (
                            observation.tag_count == 1
                            and observation.ambiguity > MAX_VISION_AMBIGUITY
                        )
                        or abs(pose.z) > MAX_VISION_Z_ERROR
                        or not 0.0 <= pose.x <= self._field_length
                        or not 0.0 <= pose.y <= self._field_width
                    )

                    robot_poses.append(pose)
                    if reject_pose:
                        rejected.append(pose)
                        continue

                    accepted.append(pose)
                    std_dev_factor = (
                        observation.average_tag_distance**2
                    ) / observation.tag_count
                    linear_std_dev = XY_STD_DEV_COEFF * std_dev_factor
                    angular_std_dev = THETA_STD_DEV_COEFF * std_dev_factor

                    observed_tags = _decode_tag_mask(int(observation.tags_list))

                    self.consumer(
                        VisionObservation(
                            pose.to_pose2d(),
                            observation.timestamp,
                            [linear_std_dev, linear_std_dev, angular_std_dev],
                            observed_tags,
                        )
                    )
                logtracer.record(f"Camera{idx} ProcessObservations")

                if tag_poses:
                    Logger.record_output(f"Vision/Camera{idx}/TagPose", tag_poses)
                if robot_poses:
                    Logger.record_output(f"Vision/Camera{idx}/RobotPoses", robot_poses)
                    Logger.record_output(
                        f"Vision/Camera{idx}/RobotPosesRejected", rejected
                    )
                    Logger.record_output(
                        f"Vision/Camera{idx}/RobotPosesAccepted", accepted
                    )
                all_tag_poses.extend(tag_poses)
                all_robot_poses.extend(robot_poses)
                all_accepted.extend(accepted)
                all_rejected.extend(rejected)
            logtracer.record("All Cameras ProcessObservations")

            if all_tag_poses:
                Logger.record_output("Vision/Summary/TagPose", all_tag_poses)
            if all_robot_poses:
                Logger.record_output("Vision/Summary/RobotPoses", all_robot_poses)
                Logger.record_output("Vision/Summary/RobotPosesRejected", all_rejected)
                Logger.record_output("Vision/Summary/RobotPosesAccepted", all_accepted)
