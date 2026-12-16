from wpimath import Pose3d, Transform3d
from wpiutil.wpistruct import uint32

try:
    from photonlibpy import PhotonCamera
except ImportError:
    PhotonCamera = None

from constants.vision import APRILTAG_FIELD_LAYOUT
from subsystems.vision.visionio import (
    ObservationType,
    VisionSubsystemIO,
    VisionSubsystemPoseObservation,
)
from util import logtracer


class VisionSubsystemIOPhotonVision(VisionSubsystemIO):
    """Guarded PhotonVision camera IO (awaiting `photonlibpy` 2027 release)."""

    def __init__(self, name: str, robot_to_camera: Transform3d) -> None:
        if PhotonCamera is None:
            raise RuntimeError("photonlibpy is not installed in this 2027 environment.")
        super().__init__()
        self.camera = PhotonCamera(name)
        self.robot_to_camera = robot_to_camera
        self.name = name

        self._tag_pose_cache: dict[int, Pose3d] = {
            i: pose
            for i in range(1, 33)
            if (pose := APRILTAG_FIELD_LAYOUT.get_tag_pose(i)) is not None
        }

    def update_camera_position(self, transform: Transform3d) -> None:
        self.robot_to_camera = transform

    def update_inputs(self, inputs: VisionSubsystemIO.VisionSubsystemIOInputs) -> None:
        inputs.connected = self.camera.isConnected()
        if not inputs.connected:
            inputs.pose_observations = []
            inputs.tag_ids = []
            return

        tag_ids: list[int] = []
        pose_observations: list[VisionSubsystemPoseObservation] = []

        for result in self.camera.getAllUnreadResults()[-2:]:
            if result.multitagResult is not None:
                field_to_camera = result.multitagResult.estimatedPose.best
                field_to_robot = field_to_camera + self.robot_to_camera.inverse()
                robot_pose = Pose3d(
                    field_to_robot.translation(), field_to_robot.rotation()
                )

                total_tag_distance = sum(
                    target.bestCameraToTarget.translation().norm()
                    for target in result.targets
                )
                used_ids = result.multitagResult.fiducialIDsUsed
                tag_ids.extend(used_ids)

                ids_condensed = 0
                for tag_id in used_ids:
                    if 1 <= tag_id <= 32:
                        ids_condensed |= 1 << (tag_id - 1)

                pose_observations.append(
                    VisionSubsystemPoseObservation(
                        result.getTimestampSeconds(),
                        robot_pose,
                        result.multitagResult.estimatedPose.ambiguity,
                        len(used_ids),
                        uint32(ids_condensed),
                        total_tag_distance / len(result.targets),
                        ObservationType.PHOTONVISION.value,
                    )
                )
            elif result.targets:
                target = result.targets[0]
                tag_pose = self._tag_pose_cache.get(target.fiducialId)
                if tag_pose is not None:
                    field_to_target = Transform3d(
                        tag_pose.translation(), tag_pose.rotation()
                    )
                    camera_to_target = target.bestCameraToTarget
                    field_to_camera = field_to_target + camera_to_target.inverse()
                    field_to_robot = field_to_camera + self.robot_to_camera.inverse()
                    robot_pose = Pose3d(
                        field_to_robot.translation(), field_to_robot.rotation()
                    )

                    tag_ids.append(target.fiducialId)
                    tag_bitmask = uint32(
                        1 << (target.fiducialId - 1)
                        if 1 <= target.fiducialId <= 32
                        else 0
                    )

                    pose_observations.append(
                        VisionSubsystemPoseObservation(
                            result.getTimestampSeconds(),
                            robot_pose,
                            target.poseAmbiguity,
                            1,
                            tag_bitmask,
                            camera_to_target.translation().norm(),
                            ObservationType.PHOTONVISION.value,
                        )
                    )
        logtracer.record(f"Camera{self.name} ProcessResults")
        inputs.pose_observations = pose_observations
        inputs.tag_ids = tag_ids
