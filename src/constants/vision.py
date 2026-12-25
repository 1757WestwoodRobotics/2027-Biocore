from dataclasses import dataclass
from math import inf, radians
from os import path

from wpimath import Pose3d, Rotation3d, Transform3d, Translation2d
from wpimath.units import inches_to_meters

try:
    import robotpy_apriltag

    AprilTagFieldLayout = getattr(robotpy_apriltag, "AprilTagFieldLayout", None)
except ImportError:
    AprilTagFieldLayout = None

from .drive import (
    BACK_LEFT_WHEEL_POSITION,
    BACK_RIGHT_WHEEL_POSITION,
    FRONT_LEFT_WHEEL_POSITION,
    FRONT_RIGHT_WHEEL_POSITION,
)
from .field import FIELD_LENGTH, FIELD_WIDTH


@dataclass(frozen=True, slots=True)
class CameraConfig:
    """NetworkTables/Sim name and robot-to-camera mount transform."""

    name: str
    transform: Transform3d


CAMERA_FOV_HORIZONTAL = 75.9  # degrees
CAMERA_FOV_VERTICAL = 47.4  # degrees
SIMULATION_VARIATION = 0.0001  # meters

CAMERA_MOUNT_HEIGHT = inches_to_meters(6.0)  # ~6 in above each swerve module
CAMERA_PITCH_DEGREES = -30.0  # negative pitch aims upward in WPILib Z-up frame


def _corner_camera_transform(
    wheel_pos: Translation2d, yaw_degrees: float
) -> Transform3d:
    return Transform3d(
        Pose3d(),
        Pose3d(
            wheel_pos.x,
            wheel_pos.y,
            CAMERA_MOUNT_HEIGHT,
            Rotation3d.from_degrees(0.0, CAMERA_PITCH_DEGREES, yaw_degrees),
        ),
    )


CAMERAS: tuple[CameraConfig, ...] = (
    CameraConfig(
        "limelight-fl", _corner_camera_transform(FRONT_LEFT_WHEEL_POSITION, 45.0)
    ),
    CameraConfig(
        "limelight-fr", _corner_camera_transform(FRONT_RIGHT_WHEEL_POSITION, -45.0)
    ),
    CameraConfig(
        "limelight-bl", _corner_camera_transform(BACK_LEFT_WHEEL_POSITION, 135.0)
    ),
    CameraConfig(
        "limelight-br", _corner_camera_transform(BACK_RIGHT_WHEEL_POSITION, -135.0)
    ),
)

MAX_VISION_AMBIGUITY = 0.3
MAX_VISION_Z_ERROR = 0.75  # meters
XY_STD_DEV_COEFF = 0.02  # meters
THETA_STD_DEV_COEFF = inf  # radians


class _AprilTagFieldLayoutDict:
    """
    Lightweight field layout backed by `APRILTAG_POSITIONS`
    until 2027 AprilTagFieldLayout ships.

    oopsies
    """

    def __init__(self, tags: dict[int, Pose3d]) -> None:
        self._tags = tags

    def get_tag_pose(self, tag_id: int) -> Pose3d | None:
        return self._tags.get(tag_id)

    def get_field_length(self) -> float:
        return FIELD_LENGTH

    def get_field_width(self) -> float:
        return FIELD_WIDTH


def _tag_pose(
    x_in: float, y_in: float, z_in: float, pitch_deg: float, yaw_deg: float
) -> Pose3d:
    return Pose3d(
        inches_to_meters(x_in),
        inches_to_meters(y_in),
        inches_to_meters(z_in),
        Rotation3d(0.0, radians(pitch_deg), radians(yaw_deg)),
    )


APRILTAG_POSITIONS: dict[int, Pose3d] = {
    1: _tag_pose(657.37, 25.80, 58.50, 0.0, 126.0),
    2: _tag_pose(657.37, 291.20, 58.50, 0.0, 234.0),
    3: _tag_pose(455.15, 317.15, 51.25, 0.0, 270.0),
    4: _tag_pose(365.20, 241.64, 73.54, 30.0, 0.0),
    5: _tag_pose(365.20, 75.39, 73.54, 30.0, 0.0),
    6: _tag_pose(530.49, 130.17, 12.13, 0.0, 300.0),
    7: _tag_pose(546.87, 158.50, 12.13, 0.0, 0.0),
    8: _tag_pose(530.49, 186.83, 12.13, 0.0, 60.0),
    9: _tag_pose(497.77, 186.83, 12.13, 0.0, 120.0),
    10: _tag_pose(481.39, 158.50, 12.13, 0.0, 180.0),
    11: _tag_pose(497.77, 130.17, 12.13, 0.0, 240.0),
    12: _tag_pose(33.51, 25.80, 58.50, 0.0, 54.0),
    13: _tag_pose(33.51, 291.20, 58.50, 0.0, 306.0),
    14: _tag_pose(325.68, 241.64, 73.54, 30.0, 180.0),
    15: _tag_pose(325.68, 75.39, 73.54, 30.0, 180.0),
    16: _tag_pose(235.73, -0.15, 51.25, 0.0, 90.0),
    17: _tag_pose(160.39, 130.17, 12.13, 0.0, 240.0),
    18: _tag_pose(144.00, 158.50, 12.13, 0.0, 180.0),
    19: _tag_pose(160.39, 186.83, 12.13, 0.0, 120.0),
    20: _tag_pose(193.10, 186.83, 12.13, 0.0, 60.0),
    21: _tag_pose(209.49, 158.50, 12.13, 0.0, 0.0),
    22: _tag_pose(193.10, 130.17, 12.13, 0.0, 300.0),
}

APRILTAG_FIELD_LAYOUT = (
    AprilTagFieldLayout(
        path.join(
            path.dirname(__file__),
            "..",
            "deploy",
            "apriltags",
            "2026-rebuilt-andymark.json",
        )
    )
    if AprilTagFieldLayout is not None
    else _AprilTagFieldLayoutDict(APRILTAG_POSITIONS)
)
