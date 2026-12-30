"""Numerical, synchronization and publication checks without a running simulator."""
from math import degrees, pi, radians
from unittest.mock import patch

import pytest

from evaluate_lidar import Recording, OUTPUTS, append_sample, interpolate, wheel_to_map


def recording():
    d = Recording((10, 0, 0), gap=0.1)
    d.origin = (0, 2, 0, 0)
    d.gt = [(0, 10, 0, 0), (100_000_000, 11, 0, 0)]
    d.wheel = [(0, 2, 0, 0), (50_000_000, 2.5, 0, 0), (100_000_000, 3, 0, 0)]
    d.icp = [(25_000_000, 10.25, 1, pi/2), (75_000_000, 10.75, 1, pi/2)]
    d.scans = [(t,) for t in (25_000_000, 50_000_000, 75_000_000)]
    return d


def test_common_time_and_absolute_bias():
    df, m = recording().evaluate()
    assert df.time_ns.tolist() == [25_000_000, 75_000_000]
    assert df.x_gt.tolist() == df.x_wheel.tolist() == [10.25, 10.75]
    assert m["wheel_position_rmse_m"] == 0
    assert m["icp_position_rmse_m"] == m["icp_final_position_error_m"] == 1
    assert m["icp_heading_rmse_deg"] == 90
    assert m["icp_distance_m"] == 0.5
    assert m["scan_publication_pct"] == pytest.approx(200/3)
    assert m["observed_icp_hz"] == 20


def test_wrap_and_heading_error():
    pair = [(0, 0, 0, radians(179)), (10, 2, 4, radians(-179))]
    x, y, yaw = interpolate(pair, 5, 10)
    assert (x, y) == (1, 2)
    assert abs(degrees(yaw)) == pytest.approx(180)
    d = recording()
    d.gt = [(t, x, y, radians(179)) for t, x, y, _ in d.gt]
    d.icp = [(t, x, y, radians(-179)) for t, x, y, _ in d.icp]
    assert d.evaluate()[1]["icp_heading_rmse_deg"] == pytest.approx(2)


def test_rotated_wheel_origin():
    assert wheel_to_map((4, 6, pi), (4, 5, pi/2), (-2, -1, 0)) == pytest.approx((-1, -1, pi/2))


def test_no_extrapolation_or_wide_gaps():
    samples = [(10, 1, 1, 0), (20, 2, 2, 0)]
    for stamp in (9, 15, 21):
        assert interpolate(samples, stamp, 9) is None
    assert interpolate(samples, 20, 9) == (2, 2, 0)


def test_delayed_bracket_and_coverage():
    d = recording()
    end = d.wheel.pop()
    d.icp.append((120_000_000, 11, 0, 0))
    d.synchronize()
    assert len(d.rows) == 1
    d.wheel.append(end)
    _, m = d.evaluate()
    assert m["synchronized_samples"] == 2
    assert m["rejected_icp_samples"] == 1
    assert m["sync_coverage_pct"] == pytest.approx(200/3)


@pytest.mark.parametrize("bad", [(1,), (0,), (-1,), (3, float("nan")), (4, float("inf"))])
def test_invalid_stream(bad):
    with pytest.raises(ValueError):
        append_sample([(1,)], bad)


@pytest.mark.parametrize("gap", [0, -1, float("nan"), float("inf")])
def test_invalid_gap(gap):
    with pytest.raises(ValueError):
        Recording((0, 0, 0), gap)


@pytest.mark.parametrize("missing", ["wheel", "gt", "icp", "scans"])
def test_insufficient_data(missing):
    d = recording()
    getattr(d, missing).clear()
    with pytest.raises(ValueError):
        d.evaluate()


def test_isolated_publication_and_failure(tmp_path):
    wheel = tmp_path / "latest"
    wheel.mkdir()
    (wheel / "metrics.csv").write_text("wheel")
    latest = recording().export(tmp_path)
    assert latest == tmp_path / "lidar/latest"
    assert {f.name for f in latest.iterdir()} == set(OUTPUTS)
    saved = (latest / "metrics.csv").read_bytes()
    with patch("evaluate_lidar.plot", side_effect=RuntimeError("plot failed")):
        with pytest.raises(RuntimeError):
            recording().export(tmp_path)
    assert (latest / "metrics.csv").read_bytes() == saved
    assert (wheel / "metrics.csv").read_text() == "wheel"
    assert list(latest.parent.iterdir()) == [latest]


def test_reset_precedes_icp_and_cleanup(tmp_path):
    import signal
    from unittest.mock import Mock, call
    import run_lidar_experiment as runner

    order = Mock()
    with patch.object(runner, "rclpy"), patch.object(runner.signal, "signal"), \
            patch.object(runner, "stationary_reset", order.reset), \
            patch.object(runner, "LidarEvaluator", order.recorder), \
            patch.object(runner.subprocess, "Popen", order.launch), \
            patch.object(runner, "supervise", order.run):
        runner.main(123, tmp_path)
    assert [c[0] for c in order.mock_calls[:4]] == ["reset", "recorder", "launch", "run"]
    assert order.reset.call_args_list == [call(123)]
    command = order.launch.call_args.args[0]
    assert "use_sim_time:=true" in command
    assert "initial_x:=-1.999919" in command
    assert any(arg.lower() == "map_surface_only:=true" for arg in command)
    assert "initial_y:=-0.500001" in command
    order.launch.return_value.send_signal.assert_called_once_with(signal.SIGINT)
    order.launch.return_value.wait.assert_called_once()


def test_icp_exit_prevents_export():
    import os
    from unittest.mock import Mock
    import run_lidar_experiment as runner

    node = Mock()
    process = Mock()
    process.poll.return_value = 1
    with patch.object(runner, "Controller"), pytest.raises(RuntimeError, match="ICP node exited"):
        runner.supervise(node, os.getpid(), process)
    node.data.export.assert_not_called()
