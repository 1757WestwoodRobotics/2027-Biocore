from typing import Callable
from ntcore import NetworkTableInstance
from wpilib import RobotController
from wpimath import Pose3d, Rotation2d, Rotation3d, Transform3d
from wpiutil.wpistruct import uint32

from subsystems.vision.visionio import (
    ObservationType,
    VisionSubsystemIO,
    VisionSubsystemPoseObservation,
)
from constants.math import kRadiansPerDegree


class VisionSubsystemIOLimelight(VisionSubsystemIO):
    def __init__(
        self,
        name: str,
        transform: Transform3d,
        rotation_supplier: Callable[[], Rotation2d],
    ) -> None:
        VisionSubsystemIO.__init__(self)
        self.location = transform
        self.cameraTable = NetworkTableInstance.get_default().get_table(name)
        self.rotationSupplier = rotation_supplier
        self.validTarget = self.cameraTable.get_integer_topic("tv").subscribe(0)
        self.latencySubscriber = self.cameraTable.get_integer_topic("tl").subscribe(0)
        self.ledState = self.cameraTable.get_double_topic("ledMode").publish()
        self.ledState.set(1)

        self.megatag1 = self.cameraTable.get_double_array_topic(
            "botpose_wpiblue"
        ).subscribe([])

        self.megatag2 = self.cameraTable.get_double_array_topic(
            "botpose_orb_wpiblue"
        ).subscribe([])

        self.camPoseSetter = self.cameraTable.get_double_array_topic(
            "camerapose_robotspace_set"
        ).publish()
        self.orientationPublisher = self.cameraTable.get_double_array_topic(
            "robot_orientation_set"
        ).publish()

        self.update_camera_position(self.location)

    def update_inputs(self, inputs: VisionSubsystemIO.VisionSubsystemIOInputs) -> None:
        inputs.connected = (
            (RobotController.get_time() - self.latencySubscriber.get_last_change())
            / 1_000_000
        ) < 250
        self.orientationPublisher.set(
            [self.rotationSupplier().degrees(), 0, 0, 0, 0, 0]
        )

        NetworkTableInstance.get_default().flush()

        tag_ids: list[int] = []
        pose_observations: list[VisionSubsystemPoseObservation] = []

        for sample in self.megatag1.read_queue():
            if len(sample.value) == 0:
                continue
            tags_bitmask = 0
            for i in range(11, len(sample.value), 7):
                tag_id = int(sample.value[i])
                tag_ids.append(tag_id)
                if 1 <= tag_id <= 32:
                    tags_bitmask |= 1 << (tag_id - 1)
            pose_observations.append(
                VisionSubsystemPoseObservation(
                    sample.time * 1e-9 - sample.value[6] * 1e-3,
                    VisionSubsystemIOLimelight.parse_pose(sample.value),
                    sample.value[17] if len(sample.value) >= 18 else 0.0,
                    int(sample.value[7]),
                    uint32(tags_bitmask),
                    sample.value[9],
                    ObservationType.MEGATAG_1.value,
                )
            )

        for sample in self.megatag2.read_queue():
            if len(sample.value) == 0:
                continue
            tags_bitmask = 0
            for i in range(11, len(sample.value), 7):
                tag_id = int(sample.value[i])
                tag_ids.append(tag_id)
                if 1 <= tag_id <= 32:
                    tags_bitmask |= 1 << (tag_id - 1)
            pose_observations.append(
                VisionSubsystemPoseObservation(
                    sample.time * 1e-9 - sample.value[6] * 1e-3,
                    VisionSubsystemIOLimelight.parse_pose(sample.value),
                    0.0,
                    int(sample.value[7]),
                    uint32(tags_bitmask),
                    sample.value[9],
                    ObservationType.MEGATAG_2.value,
                )
            )

        inputs.poseObservations = pose_observations
        inputs.tagIds = tag_ids

    @staticmethod
    def parse_pose(raw_ll_array: list[float]) -> Pose3d:
        return Pose3d(
            raw_ll_array[0],
            raw_ll_array[1],
            raw_ll_array[2],
            Rotation3d(
                raw_ll_array[3] * kRadiansPerDegree,
                raw_ll_array[4] * kRadiansPerDegree,
                raw_ll_array[5] * kRadiansPerDegree,
            ),
        )

    def update_camera_position(self, transform: Transform3d) -> None:
        self.camPoseSetter.set(
            [
                transform.x,
                -transform.y,
                transform.z,
                transform.rotation().x / kRadiansPerDegree,
                -transform.rotation().y / kRadiansPerDegree,
                transform.rotation().z / kRadiansPerDegree,
            ]
        )

    def set_lights(self, light_val: bool) -> None:
        self.ledState.set(3 if light_val else 1)
