from collections.abc import Callable
from typing import Any, Optional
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

from robotstate import RobotState
from subsystems.vision.visionio import VisionSubsystemIO
from subsystems.vision.visioniophoton import VisionSubsystemIOPhotonVision
from util.convenientmath import pose3d_from_2d
from constants.vision import kApriltagFieldLayout


class VisionSubsystemIOPhotonSim(VisionSubsystemIOPhotonVision):
    visionSim: Optional[Any] = None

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
        VisionSubsystemIOPhotonVision.__init__(self, name, robot_to_camera)
        self.poseSupplier = pose_supplier

        if VisionSubsystemIOPhotonSim.visionSim is None:
            VisionSubsystemIOPhotonSim.visionSim = VisionSystemSim("main")
            VisionSubsystemIOPhotonSim.visionSim.addAprilTags(kApriltagFieldLayout)

        camera_properties = SimCameraProperties.OV9281_1920_1080()
        self.cameraSim = PhotonCameraSim(
            self.camera, camera_properties, kApriltagFieldLayout
        )
        VisionSubsystemIOPhotonSim.visionSim.addCamera(self.cameraSim, robot_to_camera)

    def update_inputs(self, inputs: VisionSubsystemIO.VisionSubsystemIOInputs) -> None:
        assert VisionSubsystemIOPhotonSim.visionSim is not None
        VisionSubsystemIOPhotonSim.visionSim.update(self.poseSupplier())
        super().update_inputs(inputs)
        cam_pose = pose3d_from_2d(RobotState.get_sim_pose()) + self.robotToCamera
        Logger.record_output("VisionSim/Cam" + self.camera.getName() + "Pose", cam_pose)
