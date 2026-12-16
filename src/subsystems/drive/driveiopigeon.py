from math import degrees, radians

from phoenix6 import BaseStatusSignal
from phoenix6.configs.pigeon2_configs import Pigeon2Configuration
from phoenix6.hardware.pigeon2 import Pigeon2

from constants import ROBOT_UPDATE_FREQUENCY
from constants.drive import CANIVORE_BUS, PIGEON_CAN_ID
from subsystems.drive.driveio import DriveIO
from util import phoenixutil


class DriveIOPigeon(DriveIO):
    """Pigeon 2 IMU hardware IO implementation."""

    def __init__(self) -> None:
        super().__init__()
        print("Starting Pigeon")
        self.gyro = Pigeon2(PIGEON_CAN_ID, CANIVORE_BUS)
        gyro_config = Pigeon2Configuration()
        phoenixutil.try_until_ok(
            5,
            lambda: self.gyro.configurator.apply(gyro_config, 0.25),
            "Pigeon config",
        )
        phoenixutil.try_until_ok(
            5, lambda: self.gyro.configurator.set_yaw(0, 0.25), "Pigeon set yaw"
        )
        self.yaw_position = self.gyro.get_yaw()
        self.yaw_velocity = self.gyro.get_angular_velocity_z_world()

        BaseStatusSignal.set_update_frequency_for_all(
            ROBOT_UPDATE_FREQUENCY, self.yaw_position, self.yaw_velocity
        )
        phoenixutil.register_signals(CANIVORE_BUS, self.yaw_position, self.yaw_velocity)
        self.gyro.optimize_bus_utilization()
        print("Finished Pigeon")

    def update_inputs(self, inputs: DriveIO.DriveIOInputs) -> None:
        inputs.connected = BaseStatusSignal.is_all_good(
            self.yaw_velocity, self.yaw_position
        )
        inputs.gyro_yaw_rad = radians(self.yaw_position.value)
        inputs.gyro_yaw_rate_rad_per_sec = radians(self.yaw_velocity.value)

    def set_yaw(self, yaw_rad: float) -> None:
        self.gyro.set_yaw(degrees(yaw_rad))
