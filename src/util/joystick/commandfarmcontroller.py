from commands2.button import CommandJoystick, Trigger
from wpilib import EventLoop


class CommandFarmController(CommandJoystick):
    """Farm simulator button box wrapper."""

    def __init__(self, port: int) -> None:
        super().__init__(port)
        self.set_x_channel(0)
        self.set_y_channel(1)
        self.set_twist_channel(2)

    def big_button(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(21, loop)
