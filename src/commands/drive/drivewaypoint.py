from collections.abc import Callable
from math import pi, radians

from commands2 import Command
from pykit.autolog import autolog_output, autologgable_output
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
from util.logtunablenumber import LoggedTunableNumber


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

        self.drive_kp = LoggedTunableNumber(
            "DriveWaypoint/driveKp", TRAJECTORY_POSITION_P_GAIN_VISION
        )
        self.drive_ki = LoggedTunableNumber(
            "DriveWaypoint/driveKi", TRAJECTORY_POSITION_I_GAIN
        )
        self.drive_kd = LoggedTunableNumber(
            "DriveWaypoint/driveKd", TRAJECTORY_POSITION_D_GAIN
        )
        self.angle_kp = LoggedTunableNumber(
            "DriveWaypoint/angleKp", TRAJECTORY_ANGLE_P_GAIN
        )
        self.angle_ki = LoggedTunableNumber(
            "DriveWaypoint/angleKi", TRAJECTORY_ANGLE_I_GAIN
        )
        self.angle_kd = LoggedTunableNumber(
            "DriveWaypoint/angleKd", TRAJECTORY_ANGLE_D_GAIN
        )

        self.drive_max_vel = LoggedTunableNumber(
            "DriveWaypoint/driveMaxVel", MAX_FORWARD_LINEAR_VELOCITY
        )
        self.drive_max_accel = LoggedTunableNumber(
            "DriveWaypoint/driveMaxAccel", MAX_FORWARD_LINEAR_ACCELERATION_WAYPOINT
        )
        self.angle_max_vel = LoggedTunableNumber(
            "DriveWaypoint/angleMaxVel", MAX_ROTATION_ANGULAR_VELOCITY
        )
        self.angle_max_accel = LoggedTunableNumber(
            "DriveWaypoint/angleMaxAccel", MAX_ROTATION_ANGULAR_ACCELERATION
        )

        self.drive_tolerance = LoggedTunableNumber(
            "DriveWaypoint/driveTolerance", inches_to_meters(2.0)
        )
        self.angle_tolerance_degrees = LoggedTunableNumber(
            "DriveWaypoint/angleToleranceDegrees", 3.0
        )

        xy_constraints = TrapezoidProfileConstraints(
            self.drive_max_vel.get(), self.drive_max_accel.get()
        )
        self.x_controller = ProfiledPIDController(
            self.drive_kp.get(),
            self.drive_ki.get(),
            self.drive_kd.get(),
            xy_constraints,
        )
        self.y_controller = ProfiledPIDController(
            self.drive_kp.get(),
            self.drive_ki.get(),
            self.drive_kd.get(),
            xy_constraints,
        )
        self.theta_controller = ProfiledPIDControllerRadians(
            self.angle_kp.get(),
            self.angle_ki.get(),
            self.angle_kd.get(),
            TrapezoidProfileRadiansConstraints(
                self.angle_max_vel.get(), self.angle_max_accel.get()
            ),
        )

        self.theta_controller.enable_continuous_input(-pi, pi)
        self.theta_controller.set_tolerance(radians(self.angle_tolerance_degrees.get()))

        def _bind_translation_controller(controller: ProfiledPIDController) -> None:
            controller.set_tolerance(self.drive_tolerance.get())
            self.drive_kp.on_change(controller.set_p)
            self.drive_ki.on_change(controller.set_i)
            self.drive_kd.on_change(controller.set_d)
            self.drive_tolerance.on_change(controller.set_tolerance)
            self.drive_max_vel.on_change(
                lambda value: controller.set_constraints(
                    TrapezoidProfileConstraints(value, self.drive_max_accel.get())
                )
            )
            self.drive_max_accel.on_change(
                lambda value: controller.set_constraints(
                    TrapezoidProfileConstraints(self.drive_max_vel.get(), value)
                )
            )

        _bind_translation_controller(self.x_controller)
        _bind_translation_controller(self.y_controller)

        self.angle_kp.on_change(self.theta_controller.set_p)
        self.angle_ki.on_change(self.theta_controller.set_i)
        self.angle_kd.on_change(self.theta_controller.set_d)
        self.angle_max_vel.on_change(
            lambda value: self.theta_controller.set_constraints(
                TrapezoidProfileRadiansConstraints(value, self.angle_max_accel.get())
            )
        )
        self.angle_max_accel.on_change(
            lambda value: self.theta_controller.set_constraints(
                TrapezoidProfileRadiansConstraints(self.angle_max_vel.get(), value)
            )
        )
        self.angle_tolerance_degrees.on_change(
            lambda value: self.theta_controller.set_tolerance(radians(value))
        )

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
            absolute_output, DriveSubsystem.CoordinateMode.FieldRelative
        )

    @autolog_output("waypoint/atPosition")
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
