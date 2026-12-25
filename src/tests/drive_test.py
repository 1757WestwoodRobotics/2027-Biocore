from wpimath import Pose2d, Rotation2d, SwerveModuleVelocity

from commands.defensestate import DefenseState
from commands.drive.drivewaypoint import DriveWaypoint
from commands.resetdrive import ResetDrive
from commands.resetgyro import ResetGyro
from subsystems.drive.driveio import DriveIO
from subsystems.drive.drivesubsystem import DriveSubsystem
from subsystems.drive.swervemodule import SwerveModule
from subsystems.drive.swervemoduleio import SwerveModuleIO


class _RecordingModuleIO(SwerveModuleIO):
    def __init__(self, name: str) -> None:
        super().__init__(name)
        self.last_velocity_target: float | None = None
        self.last_angle_target: Rotation2d | None = None

    def set_wheel_linear_velocity_target(
        self, wheel_linear_velocity_target: float
    ) -> None:
        self.last_velocity_target = wheel_linear_velocity_target

    def set_swerve_angle_target(self, swerve_angle_target: Rotation2d) -> None:
        self.last_angle_target = swerve_angle_target


def test_swerve_module_optimizes_angle() -> None:
    io = _RecordingModuleIO("fl")
    module = SwerveModule("fl", io)
    module.apply_state(SwerveModuleVelocity(1.0, Rotation2d.from_degrees(180.0)))
    assert io.last_velocity_target is not None
    assert io.last_velocity_target < 0.0
    assert io.last_angle_target is not None
    assert abs(io.last_angle_target.radians()) < 1e-6


class _SteeredModuleIO(_RecordingModuleIO):
    def __init__(self, name: str, wheel_vel_rad_s: float) -> None:
        super().__init__(name)
        self._wheel_vel = wheel_vel_rad_s

    def update_inputs(self, inputs: SwerveModuleIO.SwerveModuleIOInputs) -> None:
        inputs.drive_velocity = self._wheel_vel
        inputs.turn_position = 0.0


def test_defense_state_and_apply_states() -> None:
    drive = DriveSubsystem(
        DriveIO(),
        (
            _SteeredModuleIO("fl", 10.0),
            _SteeredModuleIO("fr", -10.0),
            _SteeredModuleIO("bl", 10.0),
            _SteeredModuleIO("br", -10.0),
        ),
    )
    drive.defense_state()
    drive.arcade_drive_with_factors(
        0.5, 0.5, 0.0, DriveSubsystem.CoordinateMode.FIELD_RELATIVE
    )
    drive.periodic()
    # Differential left/right wheel velocities produce non-zero yaw rate in simulation
    assert drive.get_angular_velocity() != 0.0


def test_drive_waypoint_and_reset_commands() -> None:
    drive = DriveSubsystem(
        DriveIO(),
        (
            SwerveModuleIO("fl"),
            SwerveModuleIO("fr"),
            SwerveModuleIO("bl"),
            SwerveModuleIO("br"),
        ),
    )
    waypoint = DriveWaypoint(
        drive, lambda: 0.0, lambda: 0.0, lambda: Pose2d(1.0, 2.0, Rotation2d())
    )
    waypoint.initialize()
    waypoint.execute()
    assert DefenseState(drive).is_finished() is True
    assert ResetDrive(drive).is_finished() is True
    assert ResetGyro(drive).is_finished() is True
