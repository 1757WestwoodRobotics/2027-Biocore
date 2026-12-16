from typing import Callable, List
from commands2 import Subsystem
from pykit.logger import Logger

from subsystems.vision.visionio import VisionSubsystemIO

from constants.vision import (
    kApriltagFieldLayout,
    kMaxVisionZError,
    kMaxVisionAmbiguity,
    kXyStdDevCoeff,
    kThetaStdDevCoeff,
)
from util.logtracer import LogTracer
from util.robotposeestimator import VisionObservation

# Number of April tags on the field — matches 32-bit uint32 bitmask
_MAX_TAG_ID = 32


class VisionSubsystem(Subsystem):
    def __init__(
        self,
        vision_consumer: Callable[[VisionObservation], None],
        io: List[VisionSubsystemIO],
    ) -> None:
        Subsystem.__init__(self)
        self.set_name(type(self).__name__)
        self.consumer = vision_consumer
        self.io = io

        self.inputs: list[VisionSubsystemIO.VisionSubsystemIOInputs] = [
            VisionSubsystemIO.VisionSubsystemIOInputs() for _ in io
        ]

        # Cache tag poses at init to avoid repeated field layout lookups
        self._tagPoseCache: dict[int, object] = {}
        for i in range(1, _MAX_TAG_ID + 1):
            pose = kApriltagFieldLayout.get_tag_pose(i)
            if pose is not None:
                self._tagPoseCache[i] = pose

        # Cache field bounds to avoid method calls in the hot loop
        self._fieldLength = kApriltagFieldLayout.get_field_length()
        self._fieldWidth = kApriltagFieldLayout.get_field_width()

    # pylint:disable-next=too-many-locals, too-many-branches
    def periodic(self) -> None:
        LogTracer.reset_outer("VisionSubsystem")
        for idx, (i, inp) in enumerate(zip(self.io, self.inputs)):
            i.update_inputs(inp)
            Logger.process_inputs(f"Vision/Camera{idx}", self.inputs[idx])
        LogTracer.record("All Cameras UpdateInputs")

        all_tag_poses = []
        all_robot_poses = []
        all_robot_poses_accepted = []
        all_robot_poses_rejected = []

        LogTracer.reset()
        for idx, camera in enumerate(self.inputs):
            tag_poses = []
            robot_poses = []
            robot_poses_accepted = []
            robot_poses_rejected = []

            for tag_id in camera.tagIds:
                tag_pose = self._tagPoseCache.get(tag_id)
                if tag_pose is not None:
                    tag_poses.append(tag_pose)

            for observation in camera.poseObservations:
                reject_pose = (
                    observation.tagCount == 0
                    or (
                        observation.tagCount == 1
                        and observation.ambiguity > kMaxVisionAmbiguity
                    )
                    or abs(observation.pose.z) > kMaxVisionZError
                    or observation.pose.x < 0.0
                    or observation.pose.x > self._fieldLength
                    or observation.pose.y < 0.0
                    or observation.pose.y > self._fieldWidth
                )

                robot_poses.append(observation.pose)
                if reject_pose:
                    robot_poses_rejected.append(observation.pose)
                    continue

                robot_poses_accepted.append(observation.pose)

                std_dev_factor = (
                    pow(observation.averageTagDistance, 2.0) / observation.tagCount
                )
                linear_std_dev = kXyStdDevCoeff * std_dev_factor
                angular_std_dev = kThetaStdDevCoeff * std_dev_factor

                # Extract tag IDs from bitmask — only iterate up to _MAX_TAG_ID
                observed_tags = []
                tags_list = int(observation.tagsList)
                for tag_id in range(_MAX_TAG_ID):
                    if tags_list & (1 << tag_id):
                        observed_tags.append(
                            tag_id + 1
                        )  # add 1 since tag IDs are 1-indexed but bitmask is 0-indexed

                self.consumer(
                    VisionObservation(
                        observation.pose.to_pose2d(),
                        observation.timestamp,
                        [linear_std_dev, linear_std_dev, angular_std_dev],
                        observed_tags,
                    )
                )
            LogTracer.record(f"Camera{idx} ProcessObservations")

            # Only log per-camera data when there are observations to report
            if len(tag_poses) > 0:
                Logger.record_output(f"Vision/Camera{idx}/TagPose", tag_poses)
            if len(robot_poses) > 0:
                Logger.record_output(f"Vision/Camera{idx}/RobotPoses", robot_poses)
                Logger.record_output(
                    f"Vision/Camera{idx}/RobotPosesRejected", robot_poses_rejected
                )
                Logger.record_output(
                    f"Vision/Camera{idx}/RobotPosesAccepted", robot_poses_accepted
                )
            all_tag_poses.extend(tag_poses)
            all_robot_poses.extend(robot_poses)
            all_robot_poses_accepted.extend(robot_poses_accepted)
            all_robot_poses_rejected.extend(robot_poses_rejected)
        LogTracer.record("All Cameras ProcessObservations")

        # Only log summary data when there are observations
        if len(all_tag_poses) > 0:
            Logger.record_output("Vision/Summary/TagPose", all_tag_poses)
        if len(all_robot_poses) > 0:
            Logger.record_output("Vision/Summary/RobotPoses", all_robot_poses)
            Logger.record_output(
                "Vision/Summary/RobotPosesRejected", all_robot_poses_rejected
            )
            Logger.record_output(
                "Vision/Summary/RobotPosesAccepted", all_robot_poses_accepted
            )
        LogTracer.record_total()
