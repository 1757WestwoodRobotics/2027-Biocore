from dataclasses import dataclass
import math

from phoenix6 import CANBus
from phoenix6.configs.talon_fx_configs import CurrentLimitsConfigs
from wpimath import DCMotor, SwerveDrive4Kinematics, Translation2d
from wpimath.units import inches_to_meters


@dataclass(frozen=True, slots=True)
class PIDGains:
    """Closed-loop PID + feedforward gains."""

    p: float
    i: float = 0.0
    d: float = 0.0
    v: float = 0.0
    s: float = 0.0


@dataclass(frozen=True, slots=True)
class SwerveModuleConfig:
    """Hardware IDs, inversions, gearing, and geometry for one swerve corner."""

    name: str
    wheel_position: Translation2d
    drive_motor_id: int
    drive_inverted: bool
    drive_gearing: float
    steer_motor_id: int
    steer_inverted: bool
    steer_gearing: float
    encoder_id: int
    encoder_offset: float
    canbus: CANBus


# Robot physical parameters
ROBOT_WIDTH = inches_to_meters(30.5)
ROBOT_LENGTH = inches_to_meters(24.5)

SWERVE_MODULE_OFFSET_WIDTH = inches_to_meters(12.375)
SWERVE_MODULE_OFFSET_LENGTH = inches_to_meters(9.375)
SWERVE_MODULE_RADIUS = math.hypot(
    SWERVE_MODULE_OFFSET_WIDTH, SWERVE_MODULE_OFFSET_LENGTH
)

FRONT_LEFT_WHEEL_POSITION = Translation2d(
    SWERVE_MODULE_OFFSET_LENGTH, SWERVE_MODULE_OFFSET_WIDTH
)
FRONT_RIGHT_WHEEL_POSITION = Translation2d(
    SWERVE_MODULE_OFFSET_LENGTH, -SWERVE_MODULE_OFFSET_WIDTH
)
BACK_LEFT_WHEEL_POSITION = Translation2d(
    -SWERVE_MODULE_OFFSET_LENGTH, SWERVE_MODULE_OFFSET_WIDTH
)
BACK_RIGHT_WHEEL_POSITION = Translation2d(
    -SWERVE_MODULE_OFFSET_LENGTH, -SWERVE_MODULE_OFFSET_WIDTH
)

WHEEL_DIAMETER = inches_to_meters(4.0)
WHEEL_RADIUS = WHEEL_DIAMETER / 2
WHEEL_CIRCUMFERENCE = WHEEL_RADIUS * math.tau

DRIVE_GEARING_RATIO = (54 / 14) * (25 / 32) * (30 / 15)
"""L2 gearing ratio."""

STEER_GEARING_RATIO_MK5I = 26.0
STEER_GEARING_RATIO_MK5N = 287 / 11

MAX_MOTOR_ANGULAR_VELOCITY = DCMotor.kraken_x60().free_speed
MAX_WHEEL_ANGULAR_VELOCITY = MAX_MOTOR_ANGULAR_VELOCITY / DRIVE_GEARING_RATIO
MAX_WHEEL_LINEAR_VELOCITY = WHEEL_RADIUS * MAX_WHEEL_ANGULAR_VELOCITY
MIN_WHEEL_LINEAR_VELOCITY = 0.002

MAX_STEER_ANGULAR_VELOCITY_MK5I = MAX_MOTOR_ANGULAR_VELOCITY / STEER_GEARING_RATIO_MK5I
MAX_STEER_ANGULAR_VELOCITY_MK5N = MAX_MOTOR_ANGULAR_VELOCITY / STEER_GEARING_RATIO_MK5N

MAX_FORWARD_LINEAR_VELOCITY = MAX_WHEEL_LINEAR_VELOCITY
MAX_SIDEWAYS_LINEAR_VELOCITY = MAX_WHEEL_LINEAR_VELOCITY
MAX_ROTATION_ANGULAR_VELOCITY = MAX_WHEEL_LINEAR_VELOCITY / SWERVE_MODULE_RADIUS

MAX_WHEEL_LINEAR_ACCELERATION = MAX_WHEEL_LINEAR_VELOCITY
MAX_FORWARD_LINEAR_ACCELERATION = MAX_WHEEL_LINEAR_ACCELERATION
MAX_FORWARD_LINEAR_ACCELERATION_WAYPOINT = MAX_FORWARD_LINEAR_ACCELERATION * 1.2
MAX_SIDEWAYS_LINEAR_ACCELERATION = MAX_WHEEL_LINEAR_ACCELERATION
MAX_ROTATION_ANGULAR_ACCELERATION = MAX_ROTATION_ANGULAR_VELOCITY / 0.5

DRIVE_ACCEL_LIMIT = 7

# CAN bus and Pigeon
CANIVORE_BUS = CANBus("canivore")
PIGEON_CAN_ID = 20

DRIVE_CURRENT_LIMIT = (
    CurrentLimitsConfigs()
    .with_supply_current_limit(40)
    .with_supply_current_limit_enable(True)
)
STEER_CURRENT_LIMIT = (
    CurrentLimitsConfigs()
    .with_supply_current_limit(20)
    .with_supply_current_limit_enable(True)
)

# Extra rotation compensation while translating and rotating
DRIVE_ANGULAR_VELOCITY_COEFF = 0.01

DRIVE_PID = PIDGains(p=60.0, i=0.0, d=0.0, v=0.0, s=2.3611)
STEER_PID = PIDGains(p=100.0, i=0.0, d=0.5, v=1.91, s=0.1)

NORMAL_SPEED_MULTIPLIER = 0.75
TURBO_SPEED_MULTIPLIER = 0.95

# Encoder offsets in rotations (see Phoenix Tuner Self-Test Snapshot procedure)
SWERVE_MODULES: tuple[SwerveModuleConfig, ...] = (
    SwerveModuleConfig(
        name="front_left",
        wheel_position=FRONT_LEFT_WHEEL_POSITION,
        drive_motor_id=32,
        drive_inverted=True,
        drive_gearing=DRIVE_GEARING_RATIO,
        steer_motor_id=52,
        steer_inverted=True,
        steer_gearing=STEER_GEARING_RATIO_MK5I,
        encoder_id=42,
        encoder_offset=-0.142334,
        canbus=CANIVORE_BUS,
    ),
    SwerveModuleConfig(
        name="front_right",
        wheel_position=FRONT_RIGHT_WHEEL_POSITION,
        drive_motor_id=33,
        drive_inverted=False,
        drive_gearing=DRIVE_GEARING_RATIO,
        steer_motor_id=53,
        steer_inverted=True,
        steer_gearing=STEER_GEARING_RATIO_MK5I,
        encoder_id=43,
        encoder_offset=0.281738,
        canbus=CANIVORE_BUS,
    ),
    SwerveModuleConfig(
        name="back_left",
        wheel_position=BACK_LEFT_WHEEL_POSITION,
        drive_motor_id=31,
        drive_inverted=True,
        drive_gearing=DRIVE_GEARING_RATIO,
        steer_motor_id=51,
        steer_inverted=True,
        steer_gearing=STEER_GEARING_RATIO_MK5I,
        encoder_id=41,
        encoder_offset=0.479248,
        canbus=CANIVORE_BUS,
    ),
    SwerveModuleConfig(
        name="back_right",
        wheel_position=BACK_RIGHT_WHEEL_POSITION,
        drive_motor_id=30,
        drive_inverted=False,
        drive_gearing=DRIVE_GEARING_RATIO,
        steer_motor_id=50,
        steer_inverted=True,
        steer_gearing=STEER_GEARING_RATIO_MK5I,
        encoder_id=40,
        encoder_offset=0.316162,
        canbus=CANIVORE_BUS,
    ),
)

DRIVE_KINEMATICS = SwerveDrive4Kinematics(
    *(module.wheel_position for module in SWERVE_MODULES)
)
