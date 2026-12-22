from pathlib import Path

from pykit.logger import Logger
from pykit.wpilog.wpilogwriter import WPILOGWriter
import pytest
from wpilib import RobotController

from util import flamegraph, logtracer


def test_nested_logtracer_preserves_hierarchy_and_accumulates(monkeypatch) -> None:
    now_ns = 1_000_000_000

    def fake_time() -> int:
        return now_ns

    monkeypatch.setattr(RobotController, "get_time", fake_time)
    Logger.reset()
    Logger.running = True
    Logger.cycle_count = 1
    logtracer.clear()

    with logtracer.trace("RobotPeriodic"):
        now_ns += 2_000_000  # 2 ms before child
        for _ in range(2):
            with logtracer.trace("Child"):
                now_ns += 3_000_000  # 3 ms each -> 6 ms total
                logtracer.record("Work")
        now_ns += 1_000_000  # 1 ms after children
        logtracer.record("Tail")

    assert Logger.output_table.get_double("LogTracer/RobotPeriodic/TotalMS", 0.0) == (
        pytest.approx(9.0)
    )
    assert Logger.output_table.get_double(
        "LogTracer/RobotPeriodic/Child/TotalMS", 0.0
    ) == pytest.approx(6.0)
    assert Logger.output_table.get_double(
        "LogTracer/RobotPeriodic/Child/WorkMS", 0.0
    ) == pytest.approx(6.0)
    # Tail elapsed 9 ms total wall time minus 6 ms spent in Child = 3 ms exclusive
    assert Logger.output_table.get_double(
        "LogTracer/RobotPeriodic/TailMS", 0.0
    ) == pytest.approx(3.0)

    logtracer.clear()
    Logger.reset()


def test_wpilog_real_outputs_to_flamegraph(tmp_path: Path, monkeypatch) -> None:
    now_ns = 10_000_000_000

    def fake_time() -> int:
        return now_ns

    monkeypatch.setattr(RobotController, "get_time", fake_time)
    monkeypatch.setattr(RobotController, "get_monotonic_time", fake_time)
    Logger.reset()
    Logger.AdvancedHooks.disable_robot_base_check()
    logtracer.clear()

    log_file = tmp_path / "profile.wpilog"
    Logger.add_data_receiver(WPILOGWriter(str(log_file)))
    Logger.start()

    for step_ns, module_ns in ((2_000_000, 1_000_000), (3_000_000, 1_500_000)):
        Logger.periodic_before_user()
        with logtracer.trace("RobotPeriodic"):
            with logtracer.trace("ContainerUpdate"):
                with logtracer.trace("DriveSubsystem"):
                    now_ns += step_ns
                    logtracer.record("UpdateInputs")
                    with logtracer.trace("SwerveModule/front_left"):
                        now_ns += module_ns
                        logtracer.record("GetPosition")
        Logger.periodic_after_user(step_ns + module_ns, 100_000)
        now_ns += 17_000_000

    Logger.end()
    Logger.reset()
    logtracer.clear()

    folded_path = flamegraph.write_flamegraph(log_file, fmt="folded")
    html_path = flamegraph.write_flamegraph(log_file, fmt="html")

    folded_text = folded_path.read_text(encoding="utf-8")
    assert (
        "RobotPeriodic;ContainerUpdate;DriveSubsystem;UpdateInputs 5000" in folded_text
    )
    assert (
        "RobotPeriodic;ContainerUpdate;DriveSubsystem;SwerveModule;front_left;GetPosition 2500"
        in folded_text
    )

    html_text = html_path.read_text(encoding="utf-8")
    assert "<!DOCTYPE html>" in html_text
    assert "DriveSubsystem" in html_text
    assert "GetPosition" in html_text
    assert "TIMELINE" in html_text
    assert "buildTreeForSlice" in html_text


def test_flamegraph_timeline_splices_changing_calls(
    tmp_path: Path, monkeypatch
) -> None:
    now_ns = 10_000_000_000

    def fake_time() -> int:
        return now_ns

    monkeypatch.setattr(RobotController, "get_time", fake_time)
    monkeypatch.setattr(RobotController, "get_monotonic_time", fake_time)
    Logger.reset()
    Logger.AdvancedHooks.disable_robot_base_check()
    logtracer.clear()

    log_file = tmp_path / "splice.wpilog"
    Logger.add_data_receiver(WPILOGWriter(str(log_file)))
    Logger.start()

    # Window 1 (t ~ 0.0s): AutoOnlyWork
    Logger.periodic_before_user()
    with logtracer.trace("RobotPeriodic"):
        with logtracer.trace("AutoOnlyWork"):
            now_ns += 2_000_000
    Logger.periodic_after_user(2_000_000, 100_000)

    # Advance 1.0s into Window 2: TeleopOnlyWork
    now_ns += 1_000_000_000
    Logger.periodic_before_user()
    with logtracer.trace("RobotPeriodic"):
        with logtracer.trace("TeleopOnlyWork"):
            now_ns += 4_000_000
    Logger.periodic_after_user(4_000_000, 100_000)

    Logger.end()
    Logger.reset()
    logtracer.clear()

    timeline = flamegraph.read_real_outputs_timeline(log_file, bucket_sec=0.25)
    assert timeline.duration_sec >= 0.9
    early_tree = flamegraph.build_flame_tree(
        timeline.aggregate(start_sec=0.0, end_sec=0.5)
    )
    late_tree = flamegraph.build_flame_tree(
        timeline.aggregate(start_sec=0.75, end_sec=1.5)
    )

    assert "AutoOnlyWork" in early_tree.children["RobotPeriodic"].children
    assert "TeleopOnlyWork" not in early_tree.children["RobotPeriodic"].children
    assert "TeleopOnlyWork" in late_tree.children["RobotPeriodic"].children
    assert "AutoOnlyWork" not in late_tree.children["RobotPeriodic"].children


def test_flamegraph_rejects_invalid_wpilog(tmp_path: Path) -> None:
    bad_file = tmp_path / "bad.wpilog"
    bad_file.write_text("not a wpilog", encoding="utf-8")
    with pytest.raises(ValueError, match="Invalid"):
        flamegraph.read_real_outputs_timing(bad_file)
