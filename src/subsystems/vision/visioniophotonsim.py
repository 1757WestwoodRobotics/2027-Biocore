from collections.abc import Callable
from typing import Any

from pykit.logger import Logger
from wpimath import Pose2d, Transform3d

try:
    from photonlibpy.simulation import (
        PhotonCameraSim,
        SimCameraProperties,
        VisionSystemSim,
    )
except ImportError:
    PhotonCameraSim = None
    SimCameraProperties = None
    VisionSystemSim = None

from constants.vision import APRILTAG_FIELD_LAYOUT
from subsystems.vision.visionio import VisionSubsystemIO
from subsystems.vision.visioniophoton import VisionSubsystemIOPhotonVision
from util.convenientmath import pose3d_from_2d


class VisionSubsystemIOPhotonSim(VisionSubsystemIOPhotonVision):
    """Guarded PhotonVision simulation IO (awaiting `photonlibpy` 2027 release)."""

    vision_sim: Any = None

    def __init__(
        self,
        name: str,
        robot_to_camera: Transform3d,
        pose_supplier: Callable[[], Pose2d],
    ) -> None:
        if (
            VisionSystemSim is None
            or SimCameraProperties is None
            or PhotonCameraSim is None
        ):
            raise RuntimeError("photonlibpy is not installed in this 2027 environment.")
        super().__init__(name, robot_to_camera)
        self.pose_supplier = pose_supplier

        if VisionSubsystemIOPhotonSim.vision_sim is None:
            VisionSubsystemIOPhotonSim.vision_sim = VisionSystemSim("main")
            VisionSubsystemIOPhotonSim.vision_sim.addAprilTags(APRILTAG_FIELD_LAYOUT)

        camera_properties = SimCameraProperties.OV9281_1920_1080()
        self.camera_sim = PhotonCameraSim(
            self.camera, camera_properties, APRILTAG_FIELD_LAYOUT
        )
        VisionSubsystemIOPhotonSim.vision_sim.addCamera(
            self.camera_sim, robot_to_camera
        )

    def update_inputs(self, inputs: VisionSubsystemIO.VisionSubsystemIOInputs) -> None:
        assert VisionSubsystemIOPhotonSim.vision_sim is not None
        VisionSubsystemIOPhotonSim.vision_sim.update(self.pose_supplier())
        super().update_inputs(inputs)
        cam_pose = pose3d_from_2d(self.pose_supplier()) + self.robot_to_camera
        Logger.record_output("VisionSim/Cam" + self.camera.getName() + "Pose", cam_pose)
