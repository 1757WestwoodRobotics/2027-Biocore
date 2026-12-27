from collections.abc import Callable
from math import pi, radians

from commands2 import Command
from pykit.autolog import autolog_output, autologgable_output
from pykit.logger import Logger
import tunables
from wpilib import RobotState as WPILibRobotState
from wpimath import (
    ChassisVelocities,
    Pose2d,
    ProfiledPIDController,
    ProfiledPIDControllerRadians,
    TrapezoidProfileConstraints,
    TrapezoidProfileRadiansConstraints,
)
from wpimath.units import inches_to_meters

from constants.drive import (
    MAX_FORWARD_LINEAR_ACCELERATION_WAYPOINT,
    MAX_FORWARD_LINEAR_VELOCITY,
    MAX_ROTATION_ANGULAR_ACCELERATION,
    MAX_ROTATION_ANGULAR_VELOCITY,
)
from constants.trajectory import (
    TRAJECTORY_ANGLE_D_GAIN,
    TRAJECTORY_ANGLE_I_GAIN,
    TRAJECTORY_ANGLE_P_GAIN,
    TRAJECTORY_POSITION_D_GAIN,
    TRAJECTORY_POSITION_I_GAIN,
    TRAJECTORY_POSITION_P_GAIN_VISION,
    WAYPOINT_JOYSTICK_VARIATION,
)
from robotstate import RobotState
from subsystems.drive.drivesubsystem import DriveSubsystem
from util.controltype import AnalogInput


@autologgable_output
class DriveWaypoint(Command):
    """Profiled PID drive-to-pose command with tunable gains and joystick nudge."""

    # pylint:disable-next=too-many-instance-attributes
    def __init__(
        self,
        drive: DriveSubsystem,
        x_offset: AnalogInput,
        y_offset: AnalogInput,
        target_supplier: Callable[[], Pose2d],
    ) -> None:
        super().__init__()
        self.set_name(type(self).__name__)
        self.drive = drive
        self.running = False
        self.target_supplier = target_supplier
        self.add_requirements(self.drive)

        self.x_offset = x_offset
        self.y_offset = y_offset

        xy_constraints = TrapezoidProfileConstraints(
            MAX_FORWARD_LINEAR_VELOCITY, MAX_FORWARD_LINEAR_ACCELERATION_WAYPOINT
        )
        self.x_controller = ProfiledPIDController(
            TRAJECTORY_POSITION_P_GAIN_VISION,
            TRAJECTORY_POSITION_I_GAIN,
            TRAJECTORY_POSITION_D_GAIN,
            xy_constraints,
        )
        self.y_controller = ProfiledPIDController(
            TRAJECTORY_POSITION_P_GAIN_VISION,
            TRAJECTORY_POSITION_I_GAIN,
            TRAJECTORY_POSITION_D_GAIN,
            xy_constraints,
        )
        self.theta_controller = ProfiledPIDControllerRadians(
            TRAJECTORY_ANGLE_P_GAIN,
            TRAJECTORY_ANGLE_I_GAIN,
            TRAJECTORY_ANGLE_D_GAIN,
            TrapezoidProfileRadiansConstraints(
                MAX_ROTATION_ANGULAR_VELOCITY, MAX_ROTATION_ANGULAR_ACCELERATION
            ),
        )

        tunables.publish("DriveWaypoint/xController", self.x_controller)
        tunables.publish("DriveWaypoint/yController", self.y_controller)
        tunables.publish("DriveWaypoint/thetaController", self.theta_controller)

        self.drive_tolerance = tunables.add_float(
            "DriveWaypoint/driveTolerance", inches_to_meters(2.0)
        )
        self.angle_tolerance_degrees = tunables.add_float(
            "DriveWaypoint/angleToleranceDegrees", 3.0
        )

        self.theta_controller.enable_continuous_input(-pi, pi)
        self.theta_controller.set_tolerance(radians(self.angle_tolerance_degrees.get()))
        self.target_pose = self.target_supplier()

    def initialize(self) -> None:
        self.running = True
        current_pose = RobotState.get_field_pose()
        self.x_controller.reset(current_pose.x)
        self.y_controller.reset(current_pose.y)
        self.theta_controller.reset(RobotState.get_rotation().radians(), 0)

    def execute(self) -> None:
        current_pose = RobotState.get_field_pose()
        self.target_pose = self.target_supplier()

        absolute_output = ChassisVelocities(
            self.x_controller.calculate(
                current_pose.x,
                self.target_pose.x + self.x_offset() * WAYPOINT_JOYSTICK_VARIATION,
            ),
            self.y_controller.calculate(
                current_pose.y,
                self.target_pose.y + self.y_offset() * WAYPOINT_JOYSTICK_VARIATION,
            ),
            self.theta_controller.calculate(
                RobotState.get_rotation().radians(),
                self.target_pose.rotation().radians(),
            ),
        )
        Logger.record_output("waypoint/output", absolute_output)
        self.drive.arcade_drive_with_speeds(
            absolute_output, DriveSubsystem.CoordinateMode.FIELD_RELATIVE
        )

    @autolog_output(key="waypoint/atPosition")
    def at_position(self) -> bool:
        return (
            self.x_controller.at_goal()
            and self.y_controller.at_goal()
            and self.theta_controller.at_goal()
        )

    def is_finished(self) -> bool:
        return self.at_position() if WPILibRobotState.is_autonomous() else False

    def end(self, _interrupted: bool) -> None:
        print("... DONE")
