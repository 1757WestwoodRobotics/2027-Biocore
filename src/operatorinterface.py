from commands2 import Command, cmd
from commands2.button import CommandXboxController
from wpilib import GenericHID

from constants.oi import XBOX_JOYSTICK_DEADBAND
from util.helpfultriggerwrappers import deadband, invert, sign_square
from util.joystick.commandfarmcontroller import CommandFarmController


class OperatorInterface:
    """Driver and operator controller mappings and rumble helpers."""

    def __init__(self) -> None:
        self.driver_controller = CommandXboxController(0)
        self.operator_controller = CommandFarmController(1)

        self.driver_x = sign_square(
            invert(deadband(self.driver_controller.get_left_x, XBOX_JOYSTICK_DEADBAND))
        )
        self.driver_y = sign_square(
            invert(deadband(self.driver_controller.get_left_y, XBOX_JOYSTICK_DEADBAND))
        )
        self.driver_rotation_x = invert(
            deadband(self.driver_controller.get_right_x, XBOX_JOYSTICK_DEADBAND)
        )
        self.driver_rotation_y = invert(
            deadband(self.driver_controller.get_right_y, XBOX_JOYSTICK_DEADBAND)
        )

    def rumble_controllers(self, amount: float = 1.0) -> None:
        for controller in (self.driver_controller, self.operator_controller):
            hid = controller.get_hid()
            hid.set_rumble(GenericHID.RumbleType.LEFT_RUMBLE, amount)
            hid.set_rumble(GenericHID.RumbleType.RIGHT_RUMBLE, amount)

    def rumble_controllers_command(self, amount: float = 1.0) -> Command:
        return cmd.start_end(
            lambda: self.rumble_controllers(amount),
            lambda: self.rumble_controllers(0.0),
        )
