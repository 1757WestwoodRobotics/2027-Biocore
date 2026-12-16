from commands2.button import CommandJoystick, Trigger
from wpilib import EventLoop


class CommandThrustmasterT16000M(CommandJoystick):
    """Thrustmaster T.16000M flight stick wrapper."""

    def __init__(self, port: int) -> None:
        super().__init__(port)
        self.set_x_channel(0)
        self.set_y_channel(1)
        self.set_twist_channel(2)
        self.set_throttle_channel(3)

    def trigger_button(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(1, loop)

    def top_cluster_bottom(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(2, loop)

    def top_cluster_left(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(3, loop)

    def top_cluster_right(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(4, loop)

    def right_cluster_right_top(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(5, loop)

    def right_cluster_middle_top(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(6, loop)

    def right_cluster_left_top(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(7, loop)

    def right_cluster_left_bottom(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(8, loop)

    def right_cluster_middle_bottom(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(9, loop)

    def right_cluster_right_bottom(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(10, loop)

    def left_cluster_left_top(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(11, loop)

    def left_cluster_middle_top(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(12, loop)

    def left_cluster_right_top(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(13, loop)

    def left_cluster_right_bottom(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(14, loop)

    def left_cluster_middle_bottom(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(15, loop)

    def left_cluster_left_bottom(self, loop: EventLoop | None = None) -> Trigger:
        return self.button(16, loop)
