from wpimath import Pose3d, Transform3d
from wpiutil.wpistruct import uint32

try:
    from photonlibpy import PhotonCamera
except ImportError:
    PhotonCamera = None

from subsystems.vision.visionio import (
    ObservationType,
    VisionSubsystemIO,
    VisionSubsystemPoseObservation,
)
from constants.vision import kApriltagFieldLayout
from util.logtracer import LogTracer


class VisionSubsystemIOPhotonVision(VisionSubsystemIO):
    def __init__(self, name: str, robot_to_camera: Transform3d) -> None:
        """
        Initializes the VisionSubsystemIOPhotonVision with a fixed-mount PhotonCamera.
        """
        if PhotonCamera is None:
            raise RuntimeError("photonlibpy is not installed in this 2027 environment.")
        VisionSubsystemIO.__init__(self)
        self.camera = PhotonCamera(name)
        self.robotToCamera = robot_to_camera
        self.name = name

        # Cache tag poses at init to avoid repeated field layout lookups in the hot loop
        self._tagPoseCache: dict[int, Pose3d | None] = {
            i: kApriltagFieldLayout.get_tag_pose(i) for i in range(1, 33)
        }

    def update_camera_position(self, transform: Transform3d) -> None:
        self.robotToCamera = transform

    def update_inputs(self, inputs: VisionSubsystemIO.VisionSubsystemIOInputs) -> None:
        inputs.connected = self.camera.isConnected()
        if not inputs.connected:
            inputs.poseObservations = []
            inputs.tagIds = []
            return

        tag_ids: list[int] = []
        pose_observations: list[VisionSubsystemPoseObservation] = []

        all_results = self.camera.getAllUnreadResults()
        for result in all_results[-2:]:
            if result.multitagResult is not None:
                field_to_camera = result.multitagResult.estimatedPose.best
                field_to_robot = field_to_camera + self.robotToCamera.inverse()
                robot_pose = Pose3d(
                    field_to_robot.translation(), field_to_robot.rotation()
                )

                total_tag_distance = 0.0
                for target in result.targets:
                    total_tag_distance += target.bestCameraToTarget.translation().norm()

                tag_ids.extend(result.multitagResult.fiducialIDsUsed)

                ids_condensed = 0
                for tag_id in result.multitagResult.fiducialIDsUsed:
                    if 1 <= tag_id <= 32:
                        ids_condensed |= 1 << (tag_id - 1)

                pose_observations.append(
                    VisionSubsystemPoseObservation(
                        result.getTimestampSeconds(),
                        robot_pose,
                        result.multitagResult.estimatedPose.ambiguity,
                        len(result.multitagResult.fiducialIDsUsed),
                        uint32(ids_condensed),
                        total_tag_distance / len(result.targets),
                        ObservationType.PHOTONVISION.value,
                    )
                )
            elif len(result.targets) > 0:
                target = result.targets[0]
                tag_pose = self._tagPoseCache.get(target.fiducialId)
                if tag_pose is not None:
                    field_to_target = Transform3d(
                        tag_pose.translation(), tag_pose.rotation()
                    )
                    camera_to_target = target.bestCameraToTarget
                    field_to_camera = field_to_target + camera_to_target.inverse()
                    field_to_robot = field_to_camera + self.robotToCamera.inverse()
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
        LogTracer.record(f"Camera{self.name} ProcessResults")
        inputs.poseObservations = pose_observations
        inputs.tagIds = tag_ids
