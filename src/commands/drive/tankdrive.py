from collections.abc import Callable

from commands2 import Command
from wpimath import (
    DifferentialDriveKinematics,
    DifferentialDriveWheelVelocities,
    ProfiledPIDController,
    TrapezoidProfileConstraints,
)

from constants.drive import (
    DRIVE_PID,
    MAX_FORWARD_LINEAR_ACCELERATION,
    MAX_FORWARD_LINEAR_VELOCITY,
    SWERVE_MODULE_OFFSET_WIDTH,
)
from subsystems.drive.drivesubsystem import DriveSubsystem


class ControlledMotor:
    """Profiled velocity scaler used by `TankDrive`."""

    def __init__(self, control: Callable[[], float]) -> None:
        self.control = lambda: control() * MAX_FORWARD_LINEAR_VELOCITY**2 * 2
        self.pid = ProfiledPIDController(
            DRIVE_PID.p,
            DRIVE_PID.i,
            DRIVE_PID.d,
            TrapezoidProfileConstraints(
                MAX_FORWARD_LINEAR_VELOCITY,
                MAX_FORWARD_LINEAR_ACCELERATION,
            ),
        )

    def __call__(self) -> float:
        return self.pid.calculate(self.control())


class TankDrive(Command):
    """Differential-style left/right stick drive mapped onto swerve chassis speeds."""

    def __init__(
        self,
        drive: DriveSubsystem,
        left: Callable[[], float],
        right: Callable[[], float],
    ) -> None:
        super().__init__()
        self.set_name(type(self).__name__)
        self.drivetrain = DifferentialDriveKinematics(SWERVE_MODULE_OFFSET_WIDTH * 2)
        self.drive = drive
        self.left = ControlledMotor(left)
        self.right = ControlledMotor(right)
        self.add_requirements(self.drive)

    def execute(self) -> None:
        target_speeds = self.drivetrain.to_chassis_velocities(
            DifferentialDriveWheelVelocities(-self.left(), -self.right())
        )
        self.drive.arcade_drive_with_speeds(
            target_speeds,
            DriveSubsystem.CoordinateMode.RobotRelative,
        )
