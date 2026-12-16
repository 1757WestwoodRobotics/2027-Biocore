import pytest
from wpimath import Pose2d, Pose3d, Translation3d

from constants import kRioCANBus
from constants.drive import (
    kBackLeftWheelPosition,
    kBackRightWheelPosition,
    kFrontLeftWheelPosition,
    kFrontRightWheelPosition,
)
from constants.field import kFieldLength
from constants.math import kMetersPerInch
from constants.vision import (
    kApriltagFieldLayout,
    kRobotToBLCameraTransform,
    kRobotToBRCameraTransform,
    kRobotToFLCameraTransform,
    kRobotToFRCameraTransform,
)
from util.fliputil import FlipUtil
from util.logtunablenumber import LoggedTunableNumber


def test_corner_camera_transforms() -> None:
    expected_z = 6 * kMetersPerInch
    corners = [
        (kRobotToFLCameraTransform, kFrontLeftWheelPosition, 1, 1),
        (kRobotToFRCameraTransform, kFrontRightWheelPosition, 1, -1),
        (kRobotToBLCameraTransform, kBackLeftWheelPosition, -1, 1),
        (kRobotToBRCameraTransform, kBackRightWheelPosition, -1, -1),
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
    assert kRioCANBus is not None
    tag_pose = kApriltagFieldLayout.get_tag_pose(1)
    assert isinstance(tag_pose, Pose3d)
    assert kApriltagFieldLayout.get_field_length() == pytest.approx(kFieldLength)
    flipped = FlipUtil.field_pose(Pose2d(1.0, 2.0, 0.0))
    assert isinstance(flipped, Pose2d)


def test_tunable_number_default() -> None:
    assert LoggedTunableNumber("test/k", 2.5).get() == 2.5
