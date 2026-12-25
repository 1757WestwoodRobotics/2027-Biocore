from enum import Enum
from math import copysign
from typing import Any

from commands2.button import Trigger
from wpilib import POVDirection

from util.controltype import AnalogInput
from util.convenientmath import map_range as _map_range, Number


class AxisButton(Trigger):
    """Trigger fired when an analog axis exceeds `threshold`."""

    def __init__(self, axis: AnalogInput, threshold: float = 0.5) -> None:
        super().__init__(lambda: axis() > threshold)


class DPadButton(Trigger):
    """Trigger fired by a controller POV D-pad direction."""

    class DPad(Enum):
        UP = (POVDirection.UP, POVDirection.UP_LEFT, POVDirection.UP_RIGHT)
        DOWN = (POVDirection.DOWN, POVDirection.DOWN_LEFT, POVDirection.DOWN_RIGHT)
        LEFT = (POVDirection.LEFT, POVDirection.UP_LEFT, POVDirection.DOWN_LEFT)
        RIGHT = (POVDirection.RIGHT, POVDirection.UP_RIGHT, POVDirection.DOWN_RIGHT)

        def matches(self, direction: POVDirection) -> bool:
            return direction in self.value

    def __init__(self, controller: Any, pov_Number: int, button: DPad) -> None:
        super().__init__(lambda: button.matches(controller.get_pov(pov_Number)))


def deadband(input_fn: AnalogInput, band: float) -> AnalogInput:
    return lambda: 0.0 if abs(val := input_fn()) <= band else val


def invert(input_fn: AnalogInput) -> AnalogInput:
    return lambda: -input_fn()


def sign_square(input_fn: AnalogInput) -> AnalogInput:
    return lambda: copysign((val := input_fn()) * val, val)


def constant_mul(input_fn: AnalogInput, val: float) -> AnalogInput:
    return lambda: val * input_fn()


def map_range(
    input_fn: AnalogInput,
    input_min: Number,
    input_max: Number,
    output_min: Number,
    output_max: Number,
) -> AnalogInput:
    return lambda: _map_range(input_fn(), input_min, input_max, output_min, output_max)


def multiply(a: AnalogInput, b: AnalogInput) -> AnalogInput:
    return lambda: a() * b()
