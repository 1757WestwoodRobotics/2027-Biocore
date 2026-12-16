from commands2 import Command, cmd
from commands2.button import CommandXboxController
from wpilib import GenericHID
from util.helpfultriggerwrappers import deadband, invert, sign_square
from util.joystick.commandfarmcontroller import CommandFarmController

from constants.oi import kXboxJoystickDeadband


class OperatorInterface:
    """
    The controls that the operator(s)/driver(s) interact with
    """

    driverController: CommandXboxController
    operatorController: CommandFarmController

    def __init__(self) -> None:
        self.driverController = CommandXboxController(0)
        self.operatorController = CommandFarmController(1)

        self.driverX = sign_square(
            invert(deadband(self.driverController.get_left_x, kXboxJoystickDeadband))
        )
        self.driverY = sign_square(
            invert(deadband(self.driverController.get_left_y, kXboxJoystickDeadband))
        )
        self.driverRotationX = invert(
            deadband(self.driverController.get_right_x, kXboxJoystickDeadband)
        )
        self.driverRotationY = invert(
            deadband(self.driverController.get_right_y, kXboxJoystickDeadband)
        )

    def rumble_controllers(self, amount: float = 1.0) -> None:
        for controller in (self.driverController, self.operatorController):
            hid = controller.get_hid()
            hid.set_rumble(GenericHID.RumbleType.LEFT_RUMBLE, amount)
            hid.set_rumble(GenericHID.RumbleType.RIGHT_RUMBLE, amount)

    def rumble_controllers_command(self, amount: float = 1.0) -> Command:
        return cmd.start_end(
            lambda: self.rumble_controllers(amount),
            lambda: self.rumble_controllers(0.0),
        )
