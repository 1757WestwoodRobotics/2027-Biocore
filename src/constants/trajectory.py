from dataclasses import dataclass

try:
    from pathplannerlib.controller import PIDConstants
except ImportError:

    # pylint: disable=invalid-name
    @dataclass(frozen=True, slots=True)
    class PIDConstants:  # type: ignore[no-redef]
        kP: float
        kI: float = 0.0
        kD: float = 0.0


TRAJECTORY_POSITION_P_GAIN_AUTO = 4.0
TRAJECTORY_POSITION_P_GAIN_VISION = 5.0
TRAJECTORY_POSITION_I_GAIN = 0.0
TRAJECTORY_POSITION_D_GAIN = 0.0

TRAJECTORY_ANGLE_P_GAIN = 3.0
TRAJECTORY_ANGLE_I_GAIN = 0.0
TRAJECTORY_ANGLE_D_GAIN = 0.0

PATH_FOLLOWING_TRANSLATION_AUTO = PIDConstants(
    TRAJECTORY_POSITION_P_GAIN_AUTO,
    TRAJECTORY_POSITION_I_GAIN,
    TRAJECTORY_POSITION_D_GAIN,
)
PATH_FOLLOWING_ROTATION = PIDConstants(
    TRAJECTORY_ANGLE_P_GAIN,
    TRAJECTORY_ANGLE_I_GAIN,
    TRAJECTORY_ANGLE_D_GAIN,
)

WAYPOINT_JOYSTICK_VARIATION = 0.1
ROTATION_P_GAIN = 0.2
ROTATION_I_GAIN = 0.0
ROTATION_D_GAIN = 0.0
