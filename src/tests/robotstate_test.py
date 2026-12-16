import pytest
from wpimath import ChassisVelocities, Pose2d, Rotation2d, SwerveModulePosition

from robotstate import RobotState
from util.robotposeestimator import VisionObservation


def test_robotstate_odometry_and_vision_fusion() -> None:
    positions = (
        SwerveModulePosition(),
        SwerveModulePosition(),
        SwerveModulePosition(),
        SwerveModulePosition(),
    )
    RobotState.reset_pose(Pose2d(1.0, 2.0, Rotation2d()))
    RobotState.periodic(Rotation2d(), 0.02, 0.0, ChassisVelocities(), positions)
    RobotState.add_vision_measurement(
        VisionObservation(Pose2d(1.2, 2.0, Rotation2d()), 0.02, [0.1, 0.1, 0.1], [1])
    )
    pose = RobotState.get_field_pose()
    assert 1.0 <= pose.x <= 1.25
    assert pose.y == 2.0


def test_robotstate_reset_gyro_and_sim_consumers() -> None:
    positions = (
        SwerveModulePosition(),
        SwerveModulePosition(),
        SwerveModulePosition(),
        SwerveModulePosition(),
    )
    sim_pose = Pose2d(3.0, 4.0, Rotation2d.from_degrees(90.0))

    def set_sim(pose: Pose2d) -> None:
        nonlocal sim_pose
        sim_pose = pose

    RobotState.sim_reset_pose_consumers.clear()
    RobotState.sim_pose_receiver_consumers.clear()
    RobotState.register_sim_pose_reset_consumer(set_sim)
    RobotState.register_sim_pose_receiver_consumer(lambda: sim_pose)

    raw_heading = Rotation2d.from_degrees(90.0)
    RobotState.periodic(raw_heading, 0.04, 0.0, ChassisVelocities(), positions)
    RobotState.reset_pose(Pose2d(3.0, 4.0, raw_heading))
    assert sim_pose == Pose2d(3.0, 4.0, raw_heading)

    # Resetting gyro to 0 deg must preserve field translation and persist across periodic()
    RobotState.reset_gyro(Rotation2d())
    assert sim_pose.x == pytest.approx(3.0)
    assert sim_pose.y == pytest.approx(4.0)
    assert sim_pose.rotation().radians() == pytest.approx(0.0)

    RobotState.periodic(raw_heading, 0.06, 0.0, ChassisVelocities(), positions)
    assert RobotState.odometry.get_pose().rotation().radians() == pytest.approx(0.0)
    assert RobotState.get_rotation().radians() == pytest.approx(0.0)
