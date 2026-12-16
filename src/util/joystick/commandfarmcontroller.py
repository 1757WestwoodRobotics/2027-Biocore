from typing import Optional
from commands2.button import CommandJoystick
from wpilib import EventLoop


class CommandFarmController(CommandJoystick):
    def __init__(self, port: int):
        super().__init__(port)
        self.set_x_channel(0)
        self.set_y_channel(1)
        self.set_twist_channel(2)

    def big_button(self, loop: Optional[EventLoop] = None):
        return self.button(21, loop)
