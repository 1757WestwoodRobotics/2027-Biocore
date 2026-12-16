from pykit.logger import Logger
from wpilib import RobotController


class LogTracer:
    innerStart: int = 0
    outerStart: int = 0

    prefix: str = ""

    @classmethod
    def reset_outer(cls, prefix: str) -> None:
        cls.outerStart = RobotController.get_time()
        cls.reset()
        cls.prefix = prefix

    @classmethod
    def reset(cls) -> None:
        cls.innerStart = RobotController.get_time()

    @classmethod
    def record(cls, action: str) -> None:
        now = RobotController.get_time()
        Logger.record_output(
            f"LogTracer/{cls.prefix}/{action}MS", (now - cls.innerStart) / 1_000_000.0
        )
        cls.innerStart = now

    @classmethod
    def record_total(cls) -> None:
        now = RobotController.get_time()
        Logger.record_output(
            f"LogTracer/{cls.prefix}/TotalMS", (now - cls.outerStart) / 1_000_000.0
        )
