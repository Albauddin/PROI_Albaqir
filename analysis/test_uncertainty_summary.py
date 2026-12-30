import numpy as np
import pandas as pd
import pytest

from summarize_uncertainty import (
    wrap,
    sample_poses,
    relative_motion,
    noise_statistics,
    export_noise_model,
)


def test_angle_wrap():
    assert wrap(np.radians(181)) == pytest.approx(
        np.radians(-179)
    )


def test_local_motion_frame():
    poses = np.array([
        [0.0, 0.0, np.pi / 2],
        [0.0, 2.0, np.pi / 2],
    ])

    motion = relative_motion(poses)

    np.testing.assert_allclose(
        motion,
        [[2.0, 0.0, 0.0]],
        atol=1e-12
    )


def test_wrapped_heading_interpolation(tmp_path):
    path = tmp_path / "poses.csv"

    pd.DataFrame({
        "time_ns": [0, 100_000_000],
        "x": [0.0, 2.0],
        "y": [0.0, 0.0],
        "yaw": np.radians([179, -179])
    }).to_csv(path, index=False)

    pose = sample_poses(
        path, np.array([50_000_000])
    )[0]

    assert pose[0] == pytest.approx(1.0)
    assert wrap(pose[2] - np.pi) == pytest.approx(
        0.0, abs=1e-10
    )


def test_reject_large_interpolation_gap(tmp_path):
    path = tmp_path / "poses.csv"

    pd.DataFrame({
        "time_ns": [0, 200_000_000],
        "x": [0.0, 1.0],
        "y": [0.0, 0.0],
        "yaw": [0.0, 0.0]
    }).to_csv(path, index=False)

    with pytest.raises(ValueError, match="gap"):
        sample_poses(path, np.array([100_000_000]))


def test_noise_statistics():
    errors = np.array([
        [1.0, 2.0, 3.0],
        [3.0, 4.0, 5.0],
        [5.0, 6.0, 7.0]
    ])

    result = noise_statistics(errors)

    np.testing.assert_allclose(
        result["bias"], [3.0, 4.0, 5.0]
    )

    np.testing.assert_allclose(
        result["covariance"], np.full((3, 3), 4.0)
    )

    np.testing.assert_allclose(
        result["uncentered_second_moment"],
        errors.T @ errors / len(errors)
    )


def test_model_export(tmp_path):
    import yaml

    errors = np.array([
        [0.1, 0.2, 0.01],
        [0.2, 0.1, -0.01],
        [0.0, 0.0, 0.00]
    ])

    output = tmp_path / "sensor_uncertainty.yaml"

    export_noise_model(
        output,
        {"wheel": [errors], "lidar": [errors]},
        tmp_path,
        1
    )

    model = yaml.safe_load(output.read_text())

    assert model["wheel_motion"]["interval_s"] == 0.2
    assert model["wheel_motion"]["sample_count"] == 3
    assert model["lidar_measurement"]["frame"] == "map"
    assert model["bias_correction_applied"] is False
