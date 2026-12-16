import importlib

from wpimath import Pose2d, Pose3d, Rotation2d, Rotation3d, Transform3d
from wpiutil.wpistruct import uint32

from constants.vision import kRobotToFLCameraTransform
from subsystems.vision.visionio import (
    ObservationType,
    VisionSubsystemIO,
    VisionSubsystemPoseObservation,
)
from subsystems.vision.visioniosim import VisionSubsystemIOSim
from subsystems.vision.visionsubsystem import VisionSubsystem
from util.robotposeestimator import VisionObservation


class _InjectedVisionIO(VisionSubsystemIO):
    def __init__(self, observations: list[VisionSubsystemPoseObservation]) -> None:
        super().__init__()
        self._observations = observations

    def update_inputs(self, inputs: VisionSubsystemIO.VisionSubsystemIOInputs) -> None:
        inputs.connected = True
        inputs.poseObservations = list(self._observations)
        inputs.tagIds = [14]

    def update_camera_position(self, transform: Transform3d) -> None:
        pass


def test_vision_sim_processes_inputs_and_bitmask() -> None:
    observations: list[VisionObservation] = []
    # Tag 14 is at ~(8.27, 6.14, 1.87) facing -X; FL camera (+45 deg yaw, -30 deg pitch)
    # on a robot at (5.2, 6.14, -45 deg) aims directly toward Tag 14.
    sim_io = VisionSubsystemIOSim(
        "limelight-fl",
        kRobotToFLCameraTransform,
        lambda: Pose2d(5.2, 6.14, Rotation2d.from_degrees(-45.0)),
    )
    vision = VisionSubsystem(observations.append, [sim_io])
    vision.periodic()
    assert len(observations) >= 1
    assert any(obs.tagsUsed for obs in observations)


def test_vision_rejects_high_ambiguity_and_out_of_bounds() -> None:
    accepted: list[VisionObservation] = []
    bad_observations = [
        VisionSubsystemPoseObservation(
            0.1, Pose3d(2.0, 2.0, 0.0, Rotation3d()), 0.9, 1, uint32(1), 2.0, 0
        ),
        VisionSubsystemPoseObservation(
            0.1, Pose3d(2.0, 2.0, 2.0, Rotation3d()), 0.1, 2, uint32(3), 2.0, 0
        ),
        VisionSubsystemPoseObservation(
            0.1,
            Pose3d(-1.0, 2.0, 0.0, Rotation3d()),
            0.1,
            2,
            uint32(3),
            2.0,
            ObservationType.PHOTONVISION.value,
        ),
    ]
    vision = VisionSubsystem(accepted.append, [_InjectedVisionIO(bad_observations)])
    vision.periodic()
    assert not accepted


def test_vision_accepts_tag_id_above_22() -> None:
    accepted: list[VisionObservation] = []
    obs_30 = VisionSubsystemPoseObservation(
        0.1,
        Pose3d(2.0, 2.0, 0.0, Rotation3d()),
        0.1,
        1,
        uint32(1 << 29),
        2.0,
        ObservationType.MEGATAG_1.value,
    )
    vision = VisionSubsystem(accepted.append, [_InjectedVisionIO([obs_30])])
    vision.periodic()
    assert len(accepted) == 1
    assert accepted[0].tagsUsed == [30]


def test_photon_modules_import_safely() -> None:
    assert importlib.import_module("subsystems.vision.visioniophoton") is not None
    assert importlib.import_module("subsystems.vision.visioniophotonsim") is not None
