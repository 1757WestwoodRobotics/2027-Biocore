from commands2.button import CommandJoystick, Trigger
from wpilib import EventLoop


class CommandTWCSThrottle(CommandJoystick):
    """Thrustmaster TWCS throttle wrapper."""

    def __init__(self, port: int) -> None:
        super().__init__(port)
        self.set_x_channel(0)
        self.set_y_channel(1)
        self.set_z_channel(2)
        self.set_throttle_channel(3)

    def thumb(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(1, loop)

    def pinky(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(2, loop)

    def ring(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(3, loop)

    def rocker_up(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(4, loop)

    def rocker_down(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(5, loop)

    def joystick_button(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(6, loop)

    def mid_cluster_up(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(7, loop)

    def mid_cluster_right(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(8, loop)

    def mid_cluster_down(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(9, loop)

    def mid_cluster_left(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(10, loop)

    def lower_cluster_up(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(11, loop)

    def lower_cluster_right(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(12, loop)

    def lower_cluster_down(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(13, loop)

    def lower_cluster_left(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(14, loop)
