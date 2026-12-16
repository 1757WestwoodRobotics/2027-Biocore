from enum import Enum
from math import copysign
from typing import Any, Callable, Tuple
from commands2.button import Trigger
from pykit.networktables.loggednetworkboolean import LoggedNetworkBoolean
from wpilib import POVDirection

from util.controltype import AnalogInput
from util.convenientmath import map_range as _map_range, number

Axis = Callable[[], float]


class AxisButton(Trigger):
    """a trigger that can be fired by an axis hitting a certain limit"""

    def __init__(self, axis: Axis, threshold: float = 0.5) -> None:
        self.axis = axis
        self.threshold = threshold
        super().__init__(lambda: self.axis() > self.threshold)


class NetworkTableButton(Trigger):
    def __init__(self, key: str) -> None:
        self.logBool = LoggedNetworkBoolean(key, False)
        self.logBool.value = False
        super().__init__(lambda: self.logBool.value)


class ModifiableJoystickButton(Trigger):
    def _active(self) -> bool:
        joystick, button = self.call()
        return bool(joystick.get_raw_button(button))

    def __init__(self, call: Callable[[], Tuple[Any, int]]) -> None:
        self.call = call
        super().__init__(self._active)


class DPadButton(Trigger):
    """a trigger that can be fired by a d pad button"""

    class DPad(Enum):
        Up = POVDirection.UP.value
        Down = POVDirection.DOWN.value
        Left = POVDirection.LEFT.value
        Right = POVDirection.RIGHT.value

        def is_num(self, direction: POVDirection) -> bool:
            return bool(direction.value & self.value)

    def __init__(self, controller: Any, pov_number: int, button: DPad) -> None:
        super().__init__(lambda: button.is_num(controller.get_pov(pov_number)))


def deadband(input_fn: AnalogInput, band: float) -> AnalogInput:
    def with_deadband() -> float:
        value = input_fn()
        if abs(value) <= band:
            return 0
        return value

    return with_deadband


def invert(input_fn: AnalogInput) -> AnalogInput:
    def inverted() -> float:
        return -1 * input_fn()

    return inverted


def sign_square(input_fn: AnalogInput) -> AnalogInput:
    def square() -> float:
        val = input_fn()
        return copysign(val * val, val)

    return square


def cubic(input_fn: AnalogInput) -> AnalogInput:
    def cube() -> float:
        val = input_fn()
        return val * val * val

    return cube


def constant_mul(input_fn: AnalogInput, val: float) -> AnalogInput:
    def multiply_by_const() -> float:
        return val * input_fn()

    return multiply_by_const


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
