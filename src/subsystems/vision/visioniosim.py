from math import hypot, sin
from typing import Callable
from wpilib import RobotController, Timer
from wpimath import (
    Pose2d,
    Pose3d,
    Rotation2d,
    Rotation3d,
    Transform3d,
    Translation3d,
)
from wpiutil.wpistruct import uint32

from subsystems.vision.visionio import (
    ObservationType,
    VisionSubsystemIO,
    VisionSubsystemPoseObservation,
)
from util.convenientmath import pose3d_from_2d
from constants.vision import (
    kCameraFOVVertical,
    kCameraFOVHorizontal,
    kSimulationVariation,
    kApriltagPositionDict,
)


class VisionSubsystemIOSim(VisionSubsystemIO):
    def __init__(
        self,
        name: str,
        robot_to_camera: Transform3d,
        pose_supplier: Callable[[], Pose2d],
    ) -> None:
        VisionSubsystemIO.__init__(self)
        self.camera = SimCamera(
            name,
            robot_to_camera,
            kCameraFOVHorizontal,
            kCameraFOVVertical,
            "ll",
        )
        self.poseSupplier = pose_supplier
        self.rng = RNG(kSimulationVariation)
        self.location = robot_to_camera

    def update_inputs(self, inputs: VisionSubsystemIO.VisionSubsystemIOInputs) -> None:
        inputs.connected = True

        sim_pose = self.poseSupplier()
        sim_pose3d = pose3d_from_2d(sim_pose)

        tag_ids: list[int] = []
        pose_observations: list[VisionSubsystemPoseObservation] = []

        for tag_id, apriltag in kApriltagPositionDict.items():
            if self.camera.can_see_target(sim_pose3d, apriltag):
                bot_to_tag_pose = Pose3d() + Transform3d(sim_pose3d, apriltag)
                avg_dist = bot_to_tag_pose.translation().norm()
                rng_offset = Transform3d(
                    Translation3d(
                        self.rng.get_normal_random() * avg_dist * avg_dist,
                        self.rng.get_normal_random() * avg_dist * avg_dist,
                        self.rng.get_normal_random() * avg_dist * avg_dist,
                    ),
                    Rotation3d(),
                )
                bot_to_tag_pose = (
                    bot_to_tag_pose + rng_offset * bot_to_tag_pose.translation().norm()
                )
                tag_ids.append(tag_id)
                bot_pose = (
                    Pose3d(
                        sim_pose3d.x,
                        sim_pose3d.y,
                        sim_pose3d.z,
                        sim_pose3d.rotation(),
                    )
                    + rng_offset
                )
                avg_dist = bot_to_tag_pose.translation().norm()
                tag_bitmask = uint32(1 << (tag_id - 1) if 1 <= tag_id <= 32 else 0)
                pose_observations.append(
                    VisionSubsystemPoseObservation(
                        RobotController.get_time() * 1e-9,
                        bot_pose,
                        0.1,
                        1,
                        tag_bitmask,
                        avg_dist,
                        ObservationType.PHOTONVISION.value,
                    )
                )

        inputs.tagIds = tag_ids
        inputs.poseObservations = pose_observations

    def update_camera_position(self, transform: Transform3d) -> None:
        self.camera.location = transform


class SimCamera:
    # pylint:disable-next=too-many-arguments, too-many-positional-arguments
    def __init__(
        self,
        name: str,
        location: Transform3d,
        horiz_fov: float,
        vert_fov: float,
        key: str,
    ) -> None:
        self.name = name
        self.location = location
        self.horizFOV = horiz_fov
        self.vertFOV = vert_fov
        self.key = key

    def can_see_target(self, bot_pose: Pose3d, target_pose: Pose3d) -> bool:
        camera_pose = bot_pose + self.location
        rel = CameraTargetRelation(camera_pose, target_pose)
        return (
            abs(rel.camToTargYaw.degrees()) < self.horizFOV / 2
            and abs(rel.camToTargPitch.degrees()) < self.vertFOV / 2
            and abs(rel.targToCamAngle.degrees()) < 90
        )


class CameraTargetRelation:
    def __init__(self, camera_pose: Pose3d, target_pose: Pose3d) -> None:
        self.cameraPose = camera_pose
        self.camToTarg = Transform3d(camera_pose, target_pose)
        self.camToTargDist = self.camToTarg.translation().norm()
        self.camToTargDistXY = hypot(
            self.camToTarg.translation().x, self.camToTarg.translation().y
        )
        self.camToTargYaw = Rotation2d(self.camToTarg.x, self.camToTarg.y)
        self.camToTargPitch = Rotation2d(self.camToTargDistXY, -self.camToTarg.z)
        self.camToTargAngle = Rotation2d(
            hypot(self.camToTargYaw.radians(), self.camToTargPitch.radians())
        )

        self.targToCam = Transform3d(target_pose, camera_pose)
        self.targToCamYaw = Rotation2d(self.targToCam.x, self.targToCam.y)
        self.targToCamPitch = Rotation2d(self.camToTargDistXY, -self.targToCam.z)
        self.targToCamAngle = Rotation2d(
            hypot(self.targToCamYaw.radians(), self.targToCamPitch.radians())
        )


class RNG:
    def __init__(self, std_dev: float) -> None:
        self.stdDev = std_dev

    def get_normal_random(self) -> float:
        return sin(1_000_000 * Timer.get_timestamp()) * self.stdDev
