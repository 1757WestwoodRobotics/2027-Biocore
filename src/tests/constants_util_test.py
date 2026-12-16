import pytest
from wpimath import Pose2d, Pose3d, Translation3d
from wpimath.units import inches_to_meters

from constants import RIO_CAN_BUS
from constants.drive import (
    BACK_LEFT_WHEEL_POSITION,
    BACK_RIGHT_WHEEL_POSITION,
    FRONT_LEFT_WHEEL_POSITION,
    FRONT_RIGHT_WHEEL_POSITION,
)
from constants.field import FIELD_LENGTH
from constants.vision import APRILTAG_FIELD_LAYOUT, CAMERAS
from util.fliputil import field_pose
from util.logtunablenumber import LoggedTunableNumber


def test_corner_camera_transforms() -> None:
    expected_z = inches_to_meters(6.0)
    by_name = {camera.name: camera.transform for camera in CAMERAS}
    corners = [
        (by_name["limelight-fl"], FRONT_LEFT_WHEEL_POSITION, 1, 1),
        (by_name["limelight-fr"], FRONT_RIGHT_WHEEL_POSITION, 1, -1),
        (by_name["limelight-bl"], BACK_LEFT_WHEEL_POSITION, -1, 1),
        (by_name["limelight-br"], BACK_RIGHT_WHEEL_POSITION, -1, -1),
    ]
    forward = Translation3d(1.0, 0.0, 0.0)
    for transform, wheel_pos, sign_x, sign_y in corners:
        assert transform.x == pytest.approx(wheel_pos.x)
        assert transform.y == pytest.approx(wheel_pos.y)
        assert transform.z == pytest.approx(expected_z)
        direction = forward.rotate_by(transform.rotation())
        assert direction.z == pytest.approx(0.5, abs=1e-3)
        assert direction.x * sign_x > 0
        assert direction.y * sign_y > 0


def test_apriltag_layout_and_fliputil() -> None:
    assert RIO_CAN_BUS is not None
    tag_pose = APRILTAG_FIELD_LAYOUT.get_tag_pose(1)
    assert isinstance(tag_pose, Pose3d)
    assert APRILTAG_FIELD_LAYOUT.get_field_length() == pytest.approx(FIELD_LENGTH)
    flipped = field_pose(Pose2d(1.0, 2.0, 0.0))
    assert isinstance(flipped, Pose2d)


def test_tunable_number_default() -> None:
    assert LoggedTunableNumber("test/k", 2.5).get() == 2.5
