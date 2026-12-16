import typing
from commands2 import Command
from wpimath import (
    DifferentialDriveKinematics,
    DifferentialDriveWheelVelocities,
    ProfiledPIDController,
    TrapezoidProfileConstraints,
)

from subsystems.drive.drivesubsystem import DriveSubsystem

from constants.drive import (
    kDrivePGain,
    kDriveIGain,
    kDriveDGain,
    kMaxForwardLinearVelocity,
    kMaxForwardLinearAcceleration,
    kSwerveModuleCenterToRobotCenterWidth,
)


class ControlledMotor:
    """
    you shouldn't need to construct this class
    it is simply a wrapper for TankDrive command
    """

    def __init__(self, control: typing.Callable[[], float]) -> None:
        self.control = lambda: control() * kMaxForwardLinearVelocity**2 * 2
        self.pid = ProfiledPIDController(
            kDrivePGain,
            kDriveIGain,
            kDriveDGain,
            TrapezoidProfileConstraints(
                kMaxForwardLinearVelocity,
                kMaxForwardLinearAcceleration,
            ),
        )

    def __call__(self) -> float:
        return self.pid.calculate(self.control())


class TankDrive(Command):
    def __init__(
        self,
        drive: DriveSubsystem,
        left: typing.Callable[[], float],
        right: typing.Callable[[], float],
    ) -> None:
        Command.__init__(self)
        self.set_name(type(self).__name__)

        self.drivetrain = DifferentialDriveKinematics(
            kSwerveModuleCenterToRobotCenterWidth * 2
        )

        self.drive = drive
        self.left = ControlledMotor(left)
        self.right = ControlledMotor(right)

        self.add_requirements(self.drive)

    def execute(self) -> None:
        left_speed = -self.left()
        right_speed = -self.right()

        target_pos = self.drivetrain.to_chassis_velocities(
            DifferentialDriveWheelVelocities(left_speed, right_speed)
        )

        self.drive.arcade_drive_with_speeds(
            target_pos,
            DriveSubsystem.CoordinateMode.RobotRelative,
        )
