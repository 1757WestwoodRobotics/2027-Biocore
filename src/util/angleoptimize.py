from math import tau, floor, pi
from wpimath import Rotation2d


def optimize_angle(current_angle: Rotation2d, target_angle: Rotation2d) -> Rotation2d:
    current_angle_rad = current_angle.radians()
    target_angle_rad = target_angle.radians()

    delta_angle = target_angle_rad - current_angle_rad
    delta_angle = delta_angle - tau * floor((delta_angle + pi) / tau)

    return Rotation2d(delta_angle + current_angle_rad)
