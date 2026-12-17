from collections.abc import Callable
from enum import Enum
from math import copysign
from typing import Any

from commands2.button import Trigger
from pykit.networktables.loggednetworkboolean import LoggedNetworkBoolean
from wpilib import POVDirection

from util.controltype import AnalogInput
from util.convenientmath import map_range as _map_range, number


class AxisButton(Trigger):
    """Trigger fired when an analog axis exceeds `threshold`."""

    def __init__(self, axis: AnalogInput, threshold: float = 0.5) -> None:
        super().__init__(lambda: axis() > threshold)


class NetworkTableButton(Trigger):
    """Trigger backed by a `LoggedNetworkBoolean` NetworkTables key."""

    def __init__(self, key: str) -> None:
        self.log_bool = LoggedNetworkBoolean(key, False)
        self.log_bool.value = False
        super().__init__(lambda: self.log_bool.value)


class ModifiableJoystickButton(Trigger):
    """Trigger reading a dynamic `(joystick, button)` pair."""

    def __init__(self, call: Callable[[], tuple[Any, int]]) -> None:
        def is_pressed() -> bool:
            joystick, button = call()
            return bool(joystick.get_raw_button(button))

        super().__init__(is_pressed)


class DPadButton(Trigger):
    """Trigger fired by a controller POV D-pad direction."""

    class DPad(Enum):
        UP = (POVDirection.UP, POVDirection.UP_LEFT, POVDirection.UP_RIGHT)
        DOWN = (POVDirection.DOWN, POVDirection.DOWN_LEFT, POVDirection.DOWN_RIGHT)
        LEFT = (POVDirection.LEFT, POVDirection.UP_LEFT, POVDirection.DOWN_LEFT)
        RIGHT = (POVDirection.RIGHT, POVDirection.UP_RIGHT, POVDirection.DOWN_RIGHT)

        def matches(self, direction: POVDirection) -> bool:
            return direction in self.value

    def __init__(self, controller: Any, pov_number: int, button: DPad) -> None:
        super().__init__(lambda: button.matches(controller.get_pov(pov_number)))


def deadband(input_fn: AnalogInput, band: float) -> AnalogInput:
    return lambda: 0.0 if abs(val := input_fn()) <= band else val


def invert(input_fn: AnalogInput) -> AnalogInput:
    return lambda: -input_fn()


def sign_square(input_fn: AnalogInput) -> AnalogInput:
    return lambda: copysign((val := input_fn()) * val, val)


def cubic(input_fn: AnalogInput) -> AnalogInput:
    return lambda: (val := input_fn()) ** 3


def constant_mul(input_fn: AnalogInput, val: float) -> AnalogInput:
    return lambda: val * input_fn()


def map_range(
    input_fn: AnalogInput,
    input_min: number,
    input_max: number,
    output_min: number,
    output_max: number,
) -> AnalogInput:
    return lambda: _map_range(input_fn(), input_min, input_max, output_min, output_max)


def multiply(a: AnalogInput, b: AnalogInput) -> AnalogInput:
    return lambda: a() * b()
