from collections.abc import Callable
from math import hypot, sin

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

from constants.vision import (
    APRILTAG_POSITIONS,
    CAMERA_FOV_HORIZONTAL,
    CAMERA_FOV_VERTICAL,
    SIMULATION_VARIATION,
)
from subsystems.vision.visionio import (
    ObservationType,
    VisionSubsystemIO,
    VisionSubsystemPoseObservation,
)
from util.convenientmath import pose3d_from_2d


class VisionSubsystemIOSim(VisionSubsystemIO):
    """Geometric FOV simulator producing AprilTag observations from `APRILTAG_POSITIONS`."""

    def __init__(
        self,
        name: str,
        robot_to_camera: Transform3d,
        pose_supplier: Callable[[], Pose2d],
    ) -> None:
        super().__init__()
        self.camera = SimCamera(
            name,
            robot_to_camera,
            CAMERA_FOV_HORIZONTAL,
            CAMERA_FOV_VERTICAL,
            "ll",
        )
        self.pose_supplier = pose_supplier
        self.rng = RNG(SIMULATION_VARIATION)
        self.location = robot_to_camera

    def update_inputs(self, inputs: VisionSubsystemIO.VisionSubsystemIOInputs) -> None:
        inputs.connected = True

        sim_pose3d = pose3d_from_2d(self.pose_supplier())
        tag_ids: list[int] = []
        pose_observations: list[VisionSubsystemPoseObservation] = []

        for tag_id, apriltag in APRILTAG_POSITIONS.items():
            if not self.camera.can_see_target(sim_pose3d, apriltag):
                continue
            bot_to_tag = Pose3d() + Transform3d(sim_pose3d, apriltag)
            avg_dist = bot_to_tag.translation().norm()
            noise_scale = avg_dist * avg_dist
            rng_offset = Transform3d(
                Translation3d(
                    self.rng.get_normal_random() * noise_scale,
                    self.rng.get_normal_random() * noise_scale,
                    self.rng.get_normal_random() * noise_scale,
                ),
                Rotation3d(),
            )
            noisy_to_tag = bot_to_tag + rng_offset * avg_dist
            tag_ids.append(tag_id)
            bot_pose = (
                Pose3d(sim_pose3d.x, sim_pose3d.y, sim_pose3d.z, sim_pose3d.rotation())
                + rng_offset
            )
            tag_bitmask = uint32(1 << (tag_id - 1) if 1 <= tag_id <= 32 else 0)
            pose_observations.append(
                VisionSubsystemPoseObservation(
                    RobotController.get_time() * 1e-9,
                    bot_pose,
                    0.1,
                    1,
                    tag_bitmask,
                    noisy_to_tag.translation().norm(),
                    ObservationType.PHOTONVISION.value,
                )
            )

        inputs.tag_ids = tag_ids
        inputs.pose_observations = pose_observations

    def update_camera_position(self, transform: Transform3d) -> None:
        self.camera.location = transform


class SimCamera:
    """Pinhole FOV check helper for simulated AprilTag cameras."""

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
        self.horiz_fov = horiz_fov
        self.vert_fov = vert_fov
        self.key = key

    def can_see_target(self, bot_pose: Pose3d, target_pose: Pose3d) -> bool:
        camera_pose = bot_pose + self.location
        rel = CameraTargetRelation(camera_pose, target_pose)
        return (
            abs(rel.cam_to_targ_yaw.degrees()) < self.horiz_fov / 2
            and abs(rel.cam_to_targ_pitch.degrees()) < self.vert_fov / 2
            and abs(rel.targ_to_cam_angle.degrees()) < 90
        )


class CameraTargetRelation:
    """Geometric angles and distances between camera and target poses."""

    def __init__(self, camera_pose: Pose3d, target_pose: Pose3d) -> None:
        self.camera_pose = camera_pose
        self.cam_to_targ = Transform3d(camera_pose, target_pose)
        self.cam_to_targ_dist = self.cam_to_targ.translation().norm()
        self.cam_to_targ_dist_xy = hypot(
            self.cam_to_targ.translation().x, self.cam_to_targ.translation().y
        )
        self.cam_to_targ_yaw = Rotation2d(self.cam_to_targ.x, self.cam_to_targ.y)
        self.cam_to_targ_pitch = Rotation2d(
            self.cam_to_targ_dist_xy, -self.cam_to_targ.z
        )
        self.cam_to_targ_angle = Rotation2d(
            hypot(self.cam_to_targ_yaw.radians(), self.cam_to_targ_pitch.radians())
        )

        self.targ_to_cam = Transform3d(target_pose, camera_pose)
        self.targ_to_cam_yaw = Rotation2d(self.targ_to_cam.x, self.targ_to_cam.y)
        self.targ_to_cam_pitch = Rotation2d(
            self.cam_to_targ_dist_xy, -self.targ_to_cam.z
        )
        self.targ_to_cam_angle = Rotation2d(
            hypot(self.targ_to_cam_yaw.radians(), self.targ_to_cam_pitch.radians())
        )


class RNG:
    """Deterministic sine-based noise generator for simulated vision."""

    def __init__(self, std_dev: float) -> None:
        self.std_dev = std_dev

    def get_normal_random(self) -> float:
        return sin(1_000_000 * Timer.get_timestamp()) * self.std_dev
