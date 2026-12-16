from math import pi
from typing import Callable

from commands2 import Command
from pykit.autolog import autolog_output
from pykit.logger import Logger
from wpilib import RobotState as WPILibRobotState
from wpimath import (
    ChassisVelocities,
    Pose2d,
    ProfiledPIDController,
    ProfiledPIDControllerRadians,
    TrapezoidProfileConstraints,
    TrapezoidProfileRadiansConstraints,
)

from robotstate import RobotState
from subsystems.drive.drivesubsystem import DriveSubsystem

from util.controltype import AnalogInput
from util.logtunablenumber import LoggedTunableNumber

from constants.trajectory import (
    kWaypointJoystickVariation,
    kTrajectoryAnglePGain,
    kTrajectoryAngleIGain,
    kTrajectoryAngleDGain,
    kTrajectoryPositionPGainVision,
    kTrajectoryPositionIGain,
    kTrajectoryPositionDGain,
)
from constants.drive import (
    kMaxForwardLinearVelocity,
    kMaxForwardLinearAccelerationWaypoint,
    kMaxRotationAngularVelocity,
    kMaxRotationAngularAcceleration,
)
from constants.math import kMetersPerInch, kRadiansPerDegree


class DriveWaypoint(Command):

    def __init__(
        self,
        drive: DriveSubsystem,
        x_offset: AnalogInput,
        y_offset: AnalogInput,
        target_supplier: Callable[[], Pose2d],
    ) -> None:
        Command.__init__(self)
        self.set_name(type(self).__name__)

        self.drive = drive

        self.running = False
        self.targetSupplier = target_supplier
        self.add_requirements(self.drive)

        self.xoff = x_offset
        self.yoff = y_offset

        self.driveKp = LoggedTunableNumber(
            "DriveWaypoint/driveKp", kTrajectoryPositionPGainVision
        )
        self.driveKi = LoggedTunableNumber(
            "DriveWaypoint/driveKi", kTrajectoryPositionIGain
        )
        self.driveKd = LoggedTunableNumber(
            "DriveWaypoint/driveKd", kTrajectoryPositionDGain
        )
        self.angleKp = LoggedTunableNumber(
            "DriveWaypoint/angleKp", kTrajectoryAnglePGain
        )
        self.angleKi = LoggedTunableNumber(
            "DriveWaypoint/angleKi", kTrajectoryAngleIGain
        )
        self.angleKd = LoggedTunableNumber(
            "DriveWaypoint/angleKd", kTrajectoryAngleDGain
        )

        self.driveMaxVel = LoggedTunableNumber(
            "DriveWaypoint/driveMaxVel", kMaxForwardLinearVelocity
        )
        self.driveMaxAccel = LoggedTunableNumber(
            "DriveWaypoint/driveMaxAccel", kMaxForwardLinearAccelerationWaypoint
        )
        self.angleMaxVel = LoggedTunableNumber(
            "DriveWaypoint/angleMaxVel", kMaxRotationAngularVelocity
        )
        self.angleMaxAccel = LoggedTunableNumber(
            "DriveWaypoint/angleMaxAccel", kMaxRotationAngularAcceleration
        )

        self.driveTolerance = LoggedTunableNumber(
            "DriveWaypoint/driveTolerance", 2 * kMetersPerInch
        )
        self.angleToleranceDegrees = LoggedTunableNumber(
            "DriveWaypoint/angleToleranceDegrees", 3.0
        )

        self.xController = ProfiledPIDController(
            self.driveKp.get(),
            self.driveKi.get(),
            self.driveKd.get(),
            TrapezoidProfileConstraints(
                self.driveMaxVel.get(), self.driveMaxAccel.get()
            ),
        )
        self.yController = ProfiledPIDController(
            self.driveKp.get(),
            self.driveKi.get(),
            self.driveKd.get(),
            TrapezoidProfileConstraints(
                self.driveMaxVel.get(), self.driveMaxAccel.get()
            ),
        )
        self.thetaController = ProfiledPIDControllerRadians(
            self.angleKp.get(),
            self.angleKi.get(),
            self.angleKd.get(),
            TrapezoidProfileRadiansConstraints(
                self.angleMaxVel.get(), self.angleMaxAccel.get()
            ),
        )

        self.thetaController.enable_continuous_input(-pi, pi)
        self.xController.set_tolerance(self.driveTolerance.get())
        self.yController.set_tolerance(self.driveTolerance.get())
        self.thetaController.set_tolerance(
            self.angleToleranceDegrees.get() * kRadiansPerDegree
        )

        self.driveKp.on_change(self.xController.set_p)
        self.driveKi.on_change(self.xController.set_i)
        self.driveKd.on_change(self.xController.set_d)

        self.driveKp.on_change(self.yController.set_p)
        self.driveKi.on_change(self.yController.set_i)
        self.driveKd.on_change(self.yController.set_d)

        self.angleKp.on_change(self.thetaController.set_p)
        self.angleKi.on_change(self.thetaController.set_i)
        self.angleKd.on_change(self.thetaController.set_d)

        self.driveMaxVel.on_change(
            lambda value: self.xController.set_constraints(
                TrapezoidProfileConstraints(value, self.driveMaxAccel.get())
            )
        )
        self.driveMaxAccel.on_change(
            lambda value: self.xController.set_constraints(
                TrapezoidProfileConstraints(self.driveMaxVel.get(), value)
            )
        )
        self.driveMaxVel.on_change(
            lambda value: self.yController.set_constraints(
                TrapezoidProfileConstraints(value, self.driveMaxAccel.get())
            )
        )
        self.driveMaxAccel.on_change(
            lambda value: self.yController.set_constraints(
                TrapezoidProfileConstraints(self.driveMaxVel.get(), value)
            )
        )

        self.angleMaxVel.on_change(
            lambda value: self.thetaController.set_constraints(
                TrapezoidProfileRadiansConstraints(value, self.angleMaxAccel.get())
            )
        )
        self.angleMaxAccel.on_change(
            lambda value: self.thetaController.set_constraints(
                TrapezoidProfileRadiansConstraints(self.angleMaxVel.get(), value)
            )
        )

        self.driveTolerance.on_change(self.xController.set_tolerance)
        self.driveTolerance.on_change(self.yController.set_tolerance)

        self.angleToleranceDegrees.on_change(
            lambda value: self.thetaController.set_tolerance(value * kRadiansPerDegree)
        )

        self.targetPose = self.targetSupplier()

    def initialize(self) -> None:
        self.running = True

        current_pose = RobotState.get_field_pose()
        self.xController.reset(current_pose.x)
        self.yController.reset(current_pose.y)

        self.thetaController.reset(RobotState.get_rotation().radians(), 0)

    def execute(self) -> None:
        current_pose = RobotState.get_field_pose()
        self.targetPose = self.targetSupplier()

        absolute_output = ChassisVelocities(
            self.xController.calculate(
                current_pose.x,
                self.targetPose.x + self.xoff() * kWaypointJoystickVariation,
            ),
            self.yController.calculate(
                current_pose.y,
                self.targetPose.y + self.yoff() * kWaypointJoystickVariation,
            ),
            self.thetaController.calculate(
                RobotState.get_rotation().radians(),
                self.targetPose.rotation().radians(),
            ),
        )
        Logger.record_output("waypoint/output", absolute_output)

        self.drive.arcade_drive_with_speeds(
            absolute_output, DriveSubsystem.CoordinateMode.FieldRelative
        )

    @autolog_output("waypoint/atPosition")
    def at_position(self) -> bool:
        return (
            self.xController.at_goal()
            and self.yController.at_goal()
            and self.thetaController.at_goal()
        )

    def is_finished(self) -> bool:
        return self.at_position() if WPILibRobotState.is_autonomous() else False

    def end(self, _interrupted: bool) -> None:
        print("... DONE")
