from collections.abc import Callable
from typing import Any

from commands2.button import Trigger
from wpilib import DriverStation, GenericHID

AnalogInput = Callable[[], float]


class ControlBase:
    """Base wrapper binding a DriverStation HID port."""

    joysticks: dict[int, Any] = {}

    def __init__(self, joy_id: int) -> None:
        if joy_id not in ControlBase.joysticks:
            ControlBase.joysticks[joy_id] = DriverStation.get_generic_hid(joy_id)
        self.controller_id = joy_id

    @classmethod
    def rumble_controllers(cls, amount: float = 1.0) -> None:
        for joystick in cls.joysticks.values():
            joystick.set_rumble(GenericHID.RumbleType.LEFT_RUMBLE, amount)
            joystick.set_rumble(GenericHID.RumbleType.RIGHT_RUMBLE, amount)

    def __call__(self) -> AnalogInput | Trigger:
        raise NotImplementedError("Should be implemented by a subtype")
