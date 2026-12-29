"""Unit tests for point cloud preprocessing (Task 2.3)."""

import numpy as np

from terrain_perception.preprocessing import (
    PreprocessConfig,
    crop_range,
    crop_robot_body,
    crop_z,
    preprocess_point_cloud,
    remove_invalid_points,
    voxel_downsample,
)


def test_remove_invalid_points():
    pts = np.array(
        [
            [1.0, 2.0, 3.0],
            [np.nan, 0.0, 0.0],
            [0.0, np.inf, 0.0],
            [0.0, 0.0, -np.inf],
            [4.0, 5.0, 6.0],
        ],
        dtype=np.float32,
    )
    clean = remove_invalid_points(pts)
    assert clean.shape == (2, 3)
    assert np.all(np.isfinite(clean))


def test_range_z_and_body_crop():
    pts = np.array(
        [
            [0.2, 0.1, 0.0],    # inside robot body & min_range
            [3.0, 0.0, 0.0],    # valid
            [25.0, 0.0, 0.0],   # beyond max_range
            [4.0, 0.0, 5.0],    # above max_z
            [4.0, 0.0, -4.0],   # below min_z
        ],
        dtype=np.float32,
    )
    out = crop_range(pts, 0.6, 20.0)
    out = crop_z(out, -2.0, 3.0)
    out = crop_robot_body(out, (-0.55, 0.55), (-0.40, 0.40), (-0.60, 0.45))
    assert out.shape == (1, 3)
    np.testing.assert_allclose(out[0], [3.0, 0.0, 0.0])


def test_voxel_downsample_centroid():
    pts = np.array(
        [
            [0.01, 0.01, 0.01],
            [0.09, 0.09, 0.09],
            [1.00, 1.00, 1.00],
        ],
        dtype=np.float32,
    )
    ds = voxel_downsample(pts, voxel_size=0.20)
    assert ds.shape == (2, 3)
    np.testing.assert_allclose(ds[0], [0.05, 0.05, 0.05], atol=1e-5)
    np.testing.assert_allclose(ds[1], [1.00, 1.00, 1.00], atol=1e-5)


def test_preprocess_stats():
    pts = np.array(
        [
            [np.nan, 0.0, 0.0],
            [0.1, 0.1, 0.0],
            [2.0, 0.0, 0.0],
            [2.02, 0.02, 0.0],
            [30.0, 0.0, 0.0],
        ],
        dtype=np.float32,
    )
    filtered, stats = preprocess_point_cloud(pts, PreprocessConfig())
    assert stats['raw'] == 5
    assert stats['after_valid'] == 4
    assert stats['after_crop'] == 2
    assert stats['after_voxel'] == 1
    assert filtered.shape == (1, 3)
