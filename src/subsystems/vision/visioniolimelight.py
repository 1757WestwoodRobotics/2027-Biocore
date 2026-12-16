from collections.abc import Callable
from math import degrees, radians

from ntcore import DoubleArraySubscriber, NetworkTableInstance
from wpilib import RobotController
from wpimath import Pose3d, Rotation2d, Rotation3d, Transform3d
from wpiutil.wpistruct import uint32

from subsystems.vision.visionio import (
    ObservationType,
    VisionSubsystemIO,
    VisionSubsystemPoseObservation,
)


class VisionSubsystemIOLimelight(VisionSubsystemIO):
    """NetworkTables Limelight MegaTag1 / MegaTag2 IO implementation."""

    def __init__(
        self,
        name: str,
        transform: Transform3d,
        rotation_supplier: Callable[[], Rotation2d],
    ) -> None:
        super().__init__()
        self.location = transform
        self.camera_table = NetworkTableInstance.get_default().get_table(name)
        self.rotation_supplier = rotation_supplier
        self.valid_target = self.camera_table.get_integer_topic("tv").subscribe(0)
        self.latency_subscriber = self.camera_table.get_integer_topic("tl").subscribe(0)
        self.led_state = self.camera_table.get_double_topic("ledMode").publish()
        self.led_state.set(1)

        self.megatag1 = self.camera_table.get_double_array_topic(
            "botpose_wpiblue"
        ).subscribe([])
        self.megatag2 = self.camera_table.get_double_array_topic(
            "botpose_orb_wpiblue"
        ).subscribe([])
        self.cam_pose_setter = self.camera_table.get_double_array_topic(
            "camerapose_robotspace_set"
        ).publish()
        self.orientation_publisher = self.camera_table.get_double_array_topic(
            "robot_orientation_set"
        ).publish()

        self.update_camera_position(self.location)

    def _read_observations(
        self,
        subscriber: DoubleArraySubscriber,
        obs_type: ObservationType,
        tag_ids: list[int],
        *,
        use_ambiguity: bool,
    ) -> list[VisionSubsystemPoseObservation]:
        observations: list[VisionSubsystemPoseObservation] = []
        for sample in subscriber.read_queue():
            if not sample.value:
                continue
            tags_bitmask = 0
            for i in range(11, len(sample.value), 7):
                tag_id = int(sample.value[i])
                tag_ids.append(tag_id)
                if 1 <= tag_id <= 32:
                    tags_bitmask |= 1 << (tag_id - 1)
            ambiguity = (
                sample.value[17] if use_ambiguity and len(sample.value) >= 18 else 0.0
            )
            observations.append(
                VisionSubsystemPoseObservation(
                    sample.time * 1e-9 - sample.value[6] * 1e-3,
                    self.parse_pose(sample.value),
                    ambiguity,
                    int(sample.value[7]),
                    uint32(tags_bitmask),
                    sample.value[9],
                    obs_type.value,
                )
            )
        return observations

    def update_inputs(self, inputs: VisionSubsystemIO.VisionSubsystemIOInputs) -> None:
        inputs.connected = (
            (RobotController.get_time() - self.latency_subscriber.get_last_change())
            / 1_000_000
        ) < 250
        self.orientation_publisher.set(
            [self.rotation_supplier().degrees(), 0, 0, 0, 0, 0]
        )
        NetworkTableInstance.get_default().flush()

        tag_ids: list[int] = []
        pose_observations = self._read_observations(
            self.megatag1, ObservationType.MEGATAG_1, tag_ids, use_ambiguity=True
        )
        pose_observations.extend(
            self._read_observations(
                self.megatag2, ObservationType.MEGATAG_2, tag_ids, use_ambiguity=False
            )
        )
        inputs.pose_observations = pose_observations
        inputs.tag_ids = tag_ids

    @staticmethod
    def parse_pose(raw_ll_array: list[float]) -> Pose3d:
        return Pose3d(
            raw_ll_array[0],
            raw_ll_array[1],
            raw_ll_array[2],
            Rotation3d(
                radians(raw_ll_array[3]),
                radians(raw_ll_array[4]),
                radians(raw_ll_array[5]),
            ),
        )

    def update_camera_position(self, transform: Transform3d) -> None:
        self.cam_pose_setter.set(
            [
                transform.x,
                -transform.y,
                transform.z,
                degrees(transform.rotation().x),
                -degrees(transform.rotation().y),
                degrees(transform.rotation().z),
            ]
        )

    def set_lights(self, light_val: bool) -> None:
        self.led_state.set(3 if light_val else 1)
