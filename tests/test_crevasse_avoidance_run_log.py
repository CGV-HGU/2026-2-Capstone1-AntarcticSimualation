import json

from scripts.crevasse_avoidance_run_log import CrevasseAvoidanceRunLogger
from scripts.crevasse_avoidance_test import TestRoute
from scripts.plot_crevasse_avoidance_run import plot_run


def test_run_logger_records_tiles_events_and_map_artifact(tmp_path, monkeypatch):
    monkeypatch.setenv("MPLCONFIGDIR", str(tmp_path / "matplotlib"))
    run_dir = tmp_path / "run"
    logger = CrevasseAvoidanceRunLogger(run_dir, TestRoute(), sample_period_steps=1)
    logger.record(
        dt=0.2, x=2950.0, y=210.0, z=5.0, yaw=1.57, phase="GOAL",
        target=(2950.0, 430.0), probe_detected=False, probe_scanning=False,
        probe_scan_confirmed=None, scan_yaw_degrees=0.0,
    )
    logger.record(
        dt=0.2, x=3010.0, y=380.0, z=5.0, yaw=1.57, phase="BYPASS_FORWARD",
        target=(3010.0, 380.0), probe_detected=True, probe_scanning=True,
        probe_scan_confirmed=True, scan_yaw_degrees=30.0,
    )
    logger.finish("goal_reached", 2950.0, 430.0)

    summary = json.loads((run_dir / "summary.json").read_text())
    assert summary["reason"] == "goal_reached"
    assert summary["tiles_visited"] == ["x0003_y0001", "x0004_y0001"]
    assert any(event["event"] == "crevasse_detected" for event in json.loads((run_dir / "events.json").read_text()))
    assert plot_run(run_dir).is_file()
