from math import copysign

from util.controltype import AnalogInput
from util.convenientmath import map_range as _map_range, Number


def deadband(input_fn: AnalogInput, band: float) -> AnalogInput:
    return lambda: 0.0 if abs(val := input_fn()) <= band else val


def invert(input_fn: AnalogInput) -> AnalogInput:
    return lambda: -input_fn()


def sign_square(input_fn: AnalogInput) -> AnalogInput:
    return lambda: copysign((val := input_fn()) * val, val)


def map_range(
    input_fn: AnalogInput,
    input_min: Number,
    input_max: Number,
    output_min: Number,
    output_max: Number,
) -> AnalogInput:
    return lambda: _map_range(input_fn(), input_min, input_max, output_min, output_max)
