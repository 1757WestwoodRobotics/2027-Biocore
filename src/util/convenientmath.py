import functools
import math
import operator
import typing
from wpimath import (
    Pose2d,
    Pose3d,
    Rotation2d,
    Rotation3d,
    Transform3d,
    Translation2d,
)

number = typing.Union[float, int]


def deadband(input_value: number, band: number) -> number:
    if abs(input_value) <= band:
        return 0
    return input_value


def clamp(input_value: float, minimum: float, maximum: float) -> float:
    return max(min(input_value, maximum), minimum)


def clamp_rotation(
    input_value: Rotation2d, minimum: Rotation2d, maximum: Rotation2d
) -> Rotation2d:
    return Rotation2d(
        clamp(input_value.radians(), minimum.radians(), maximum.radians())
    )


def normalize_rotation(input_rotation: Rotation2d) -> Rotation2d:
    """
    Normalize the given rotation to the range [-pi, pi)
    """
    input_angle = input_rotation.radians()
    return Rotation2d(
        input_angle - 2 * math.pi * math.floor((input_angle + math.pi) / (2 * math.pi))
    )


def translation_from_distance_and_rotation(
    distance: float, rotation: Rotation2d
) -> Translation2d:
    return Translation2d(distance * rotation.cos(), distance * rotation.sin())


def rotation_from_translation(translation: Translation2d) -> Rotation2d:
    return Rotation2d(math.atan2(translation.y, translation.x))


def rotate_around_point(
    pose: Pose2d, position: Translation2d, rotation: Rotation2d
) -> Pose2d:
    delta_translation = pose.translation() - position
    new_rotation = rotation + pose.rotation()

    rotated_translation = translation_from_distance_and_rotation(
        delta_translation.distance(Translation2d()),
        rotation_from_translation(delta_translation) + rotation,
    )

    return Pose2d(rotated_translation + position, new_rotation)


def map_range(
    value: number,
    input_min: number,
    input_max: number,
    output_min: number,
    output_max: number,
) -> number:
    return (value - input_min) * (output_max - output_min) / (
        input_max - input_min
    ) + output_min


def average(averageable_list: typing.List[typing.Any], initial: typing.Any):
    length = len(averageable_list)
    return functools.reduce(operator.add, averageable_list, initial) / length


def add_pose2d(a: Pose2d, b: Pose2d) -> Pose2d:
    return Pose2d(
        a.x + b.x,
        a.y + b.y,
        Rotation2d(a.rotation().radians() + b.rotation().radians()),
    )


def pose3d_from_2d(pose: Pose2d) -> Pose3d:
    return Pose3d(pose.x, pose.y, 0, Rotation3d(0, 0, pose.rotation().radians()))


def pose3d_from_transform3d(transform: Transform3d) -> Pose3d:
    return Pose3d(
        transform.translation(),
        transform.rotation(),
    )


def transform3d_from_pose3d(pose: Pose3d) -> Transform3d:
    return Transform3d(
        pose.translation(),
        pose.rotation(),
    )


def translation_dot_product(a: Translation2d, b: Translation2d) -> float:
    return a.x * b.x + a.y * b.y


def point_in_rectangle(
    rect: typing.Tuple[Translation2d, Translation2d, Translation2d, Translation2d],
    point: Translation2d,
) -> bool:
    # https://stackoverflow.com/a/37865332 cuz aint no way I can magic my way this one
    a, b, c, _ = rect
    ab = a - b
    am = a - point
    bc = b - c
    bm = b - point
    dot = translation_dot_product

    dot_ab_am = dot(ab, am)
    dot_ab_ab = dot(ab, ab)
    dot_bc_bm = dot(bc, bm)
    dot_bc_bc = dot(bc, bc)
    return 0 <= dot_ab_am <= dot_ab_ab and 0 <= dot_bc_bm <= dot_bc_bc


def point_in_circle(p1: Translation2d, c: Translation2d, r: float) -> bool:
    return (p1 - c).norm() <= r
