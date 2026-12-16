from dataclasses import dataclass, field
from enum import Enum

from pykit.autolog import autolog
from wpimath import Pose3d, Transform3d
from wpiutil.wpistruct import make_wpistruct, uint32


class ObservationType(Enum):
    MEGATAG_1 = 0
    MEGATAG_2 = 1
    PHOTONVISION = 2


@make_wpistruct(name="visionobservation")
@dataclass
class VisionSubsystemPoseObservation:
    timestamp: float = 0
    pose: Pose3d = field(default_factory=Pose3d)
    ambiguity: float = 0
    tag_count: int = 0
    tags_list: uint32 = uint32(0)
    average_tag_distance: float = 0
    observation_type: int = ObservationType.PHOTONVISION.value


class VisionSubsystemIO:
    """Hardware abstraction interface for fixed-mount AprilTag cameras."""

    @autolog
    @dataclass
    class VisionSubsystemIOInputs:
        connected: bool = False
        pose_observations: list[VisionSubsystemPoseObservation] = field(
            default_factory=list
        )
        tag_ids: list[int] = field(default_factory=list)

    def update_inputs(self, inputs: VisionSubsystemIOInputs) -> None:
        """Populate `inputs` with the latest camera observations."""

    def update_camera_position(self, transform: Transform3d) -> None:
        """Update the camera's robot-space mounting transform."""
