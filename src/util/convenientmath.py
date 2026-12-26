import math

from wpimath import (
    Pose2d,
    Pose3d,
    Rotation2d,
    Rotation3d,
    Translation2d,
)

Number = float | int


def deadband(input_value: Number, band: Number) -> Number:
    return 0 if abs(input_value) <= band else input_value


def clamp(input_value: float, minimum: float, maximum: float) -> float:
    return max(min(input_value, maximum), minimum)


def clamp_rotation(
    input_value: Rotation2d, minimum: Rotation2d, maximum: Rotation2d
) -> Rotation2d:
    return Rotation2d(
        clamp(input_value.radians(), minimum.radians(), maximum.radians())
    )


def translation_from_distance_and_rotation(
    distance: float, rotation: Rotation2d
) -> Translation2d:
    return Translation2d(distance * rotation.cos(), distance * rotation.sin())


def rotation_from_translation(translation: Translation2d) -> Rotation2d:
    return Rotation2d(math.atan2(translation.y, translation.x))


def map_range(
    value: Number,
    input_min: Number,
    input_max: Number,
    output_min: Number,
    output_max: Number,
) -> Number:
    return (value - input_min) * (output_max - output_min) / (
        input_max - input_min
    ) + output_min


def pose3d_from_2d(pose: Pose2d) -> Pose3d:
    return Pose3d(pose.x, pose.y, 0, Rotation3d(0, 0, pose.rotation().radians()))


def translation_dot_product(a: Translation2d, b: Translation2d) -> float:
    return a.x * b.x + a.y * b.y
