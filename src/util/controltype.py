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


class ControlButton(ControlBase):
    """Trigger bound to a raw HID button index."""

    def __init__(self, joy_id: int, button_idx: int) -> None:
        super().__init__(joy_id)
        self.button_idx = button_idx

    def __call__(self) -> Trigger:
        return Trigger(
            lambda: bool(
                ControlBase.joysticks[self.controller_id].get_raw_button(
                    self.button_idx
                )
            )
        )


class ControlAxis(ControlBase):
    """Analog supplier bound to a raw HID axis index."""

    def __init__(self, joy_id: int, axis_idx: int) -> None:
        super().__init__(joy_id)
        self.axis_idx = axis_idx

    def __call__(self) -> AnalogInput:
        return lambda: float(
            ControlBase.joysticks[self.controller_id].get_raw_axis(self.axis_idx)
        )


class ControlPOV(ControlBase):
    """Trigger bound to a HID POV bitmask direction value."""

    def __init__(self, joy_id: int, pov_idx: int, pov_angle: int) -> None:
        super().__init__(joy_id)
        self.pov_idx = pov_idx
        self.pov_angle = pov_angle

    def __call__(self) -> Trigger:
        return Trigger(
            lambda: ControlBase.joysticks[self.controller_id]
            .get_pov(self.pov_idx)
            .value
            == self.pov_angle
        )
