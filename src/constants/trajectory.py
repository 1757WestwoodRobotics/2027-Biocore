# Trajectory Following
from dataclasses import dataclass

try:
    from pathplannerlib.controller import PIDConstants
    from pathplannerlib.path import PathConstraints
except ImportError:

    @dataclass
    class PIDConstants:  # type: ignore[no-redef]
        kP: float
        kI: float = 0.0
        kD: float = 0.0

    @dataclass
    class PathConstraints:  # type: ignore[no-redef]
        maxVelocityMps: float
        maxAccelerationMpsSq: float
        maxAngularVelocityRps: float
        maxAngularAccelerationRpsSq: float


from .drive import (
    kMaxWheelLinearVelocity,
    kMaxWheelLinearAcceleration,
    kMaxRotationAngularVelocity,
    kMaxRotationAngularAcceleration,
)

kTrajectoryPositionPGainAuto = 4
kTrajectoryPositionPGainVision = 5
kTrajectoryPositionIGain = 0
kTrajectoryPositionDGain = 0

kTrajectoryAnglePGain = 3
kTrajectoryAngleIGain = 0
kTrajectoryAngleDGain = 0

kPathFollowingTranslationConstantsAuto = PIDConstants(
    kTrajectoryPositionPGainAuto, kTrajectoryPositionIGain, kTrajectoryPositionDGain
)
kPathFollowingTranslationConstantsVision = PIDConstants(
    kTrajectoryPositionPGainVision, kTrajectoryPositionIGain, kTrajectoryPositionDGain
)
kPathFollowingRotationConstants = PIDConstants(
    kTrajectoryAnglePGain, kTrajectoryAngleIGain, kTrajectoryAngleDGain
)

kPathfindingConstraints = PathConstraints(
    kMaxWheelLinearVelocity / 4,
    kMaxWheelLinearAcceleration / 4,
    kMaxRotationAngularVelocity / 2,
    kMaxRotationAngularAcceleration / 2,
)


# waypoint
kMaxWaypointTranslationalVelocity = kMaxWheelLinearVelocity
kMaxWaypointTranslationalAcceleration = kMaxWaypointTranslationalVelocity * 3

kWaypointJoystickVariation = 0.1
"""meters"""
kWaypointActiveKey = "waypoint/active"
kWaypointAtTargetKey = "waypoint/atPosition"

kTargetWaypointPoseKey = "waypoint/target"
kTargetWaypointXControllerKey = "waypoint/x"
kTargetWaypointYControllerKey = "waypoint/y"
kTargetWaypointThetaControllerKey = "waypoint/theta"

kRotationPGain = 0.2
kRotationIGain = 0
kRotationDGain = 0.00
