from math import pi

from wpilib import Alliance, MatchState
from wpimath import Pose2d, Rotation2d, Translation2d

from constants.field import FIELD_LENGTH, FIELD_WIDTH


def should_flip() -> bool:
    """Return True if field geometry should be mirrored for the Red alliance."""
    return MatchState.get_alliance() == Alliance.RED


def field_translation(translation: Translation2d) -> Translation2d:
    """Flip a `Translation2d` across the field when on the Red alliance."""
    if should_flip():
        return Translation2d(FIELD_LENGTH, FIELD_WIDTH) - translation
    return translation


def field_rotation(rotation: Rotation2d) -> Rotation2d:
    """Flip a `Rotation2d` by 180 degrees when on the Red alliance."""
    if should_flip():
        return rotation - Rotation2d(pi)
    return rotation


def field_pose(pose: Pose2d) -> Pose2d:
    """Flip a `Pose2d` based on the current alliance."""
    return Pose2d(
        field_translation(pose.translation()),
        field_rotation(pose.rotation()),
    )
