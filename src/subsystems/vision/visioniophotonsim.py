from collections.abc import Callable

from photonlibpy.simulation import (
    PhotonCameraSim,
    SimCameraProperties,
    VisionSystemSim,
)
from pykit.logger import Logger
from wpimath import Pose2d, Transform3d

from constants.field import FIELD
from subsystems.vision.visionio import VisionSubsystemIO
from subsystems.vision.visioniophoton import VisionSubsystemIOPhotonVision
from util.convenientmath import pose3d_from_2d


class VisionSubsystemIOPhotonSim(VisionSubsystemIOPhotonVision):
    """PhotonVision simulation IO."""

    vision_sim: VisionSystemSim | None = None

    def __init__(
        self,
        name: str,
        robot_to_camera: Transform3d,
        pose_supplier: Callable[[], Pose2d],
    ) -> None:
        super().__init__(name, robot_to_camera)
        self.pose_supplier = pose_supplier

        if VisionSubsystemIOPhotonSim.vision_sim is None:
            VisionSubsystemIOPhotonSim.vision_sim = VisionSystemSim("main")
            VisionSubsystemIOPhotonSim.vision_sim.addAprilTags(FIELD)

        camera_properties = SimCameraProperties.OV9281_1920_1080()
        self.camera_sim = PhotonCameraSim(self.camera, camera_properties, FIELD)
        VisionSubsystemIOPhotonSim.vision_sim.addCamera(
            self.camera_sim, robot_to_camera
        )

    def update_inputs(self, inputs: VisionSubsystemIO.VisionSubsystemIOInputs) -> None:
        assert VisionSubsystemIOPhotonSim.vision_sim is not None
        VisionSubsystemIOPhotonSim.vision_sim.update(self.pose_supplier())
        super().update_inputs(inputs)
        cam_pose = pose3d_from_2d(self.pose_supplier()) + self.robot_to_camera
        Logger.record_output("VisionSim/Cam" + self.camera.getName() + "Pose", cam_pose)
