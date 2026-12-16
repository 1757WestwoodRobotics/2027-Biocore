"""Robot-wide runtime configuration, timing, and CAN bus constants.

Axes Convention (right-hand rule):
    Translation: +X forward, +Y left, +Z up
    Rotation: CCW positive around each axis (Z=0 aligned with +X)
"""

from enum import Enum
import os

from phoenix6 import CANBus
from wpilib import CANPort, RobotBase

ROBOT_UPDATE_PERIOD = 1 / 50
ROBOT_UPDATE_FREQUENCY = 1 / ROBOT_UPDATE_PERIOD
ROBOT_DIAGNOSTIC_UPDATE_FREQUENCY = 10

RIO_CAN_BUS = CANBus(CANPort.CAN_S0)


class RobotMode(Enum):
    """Execution mode for robot code."""

    REAL = 1
    SIMULATION = 2
    REPLAY = 3


_SIM_MODE = RobotMode.REPLAY if os.environ.get("LOG_PATH") else RobotMode.SIMULATION
ROBOT_MODE = RobotMode.REAL if RobotBase.is_real() else _SIM_MODE

TUNING_MODE = False
