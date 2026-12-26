import math

import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo, Image

from g1_nav_perception.d435_depth_processor import (
    DepthConfig,
    d435_transform,
    filter_points,
    image_to_xyz,
)


def make_image(pixels, encoding="16UC1", big=False):
    dtype = (">" if big else "<") + ("u2" if encoding == "16UC1" else "f4")
    values = np.asarray(pixels, dtype=dtype)
    height, width = values.shape
    # Padding bytes resemble a large depth reading and must never be projected.
    image = Image(width=width, height=height, step=values.strides[0] + 2,
                  is_bigendian=int(big), encoding=encoding)
    image.data = b"".join(row.tobytes() + b"\xff\xff" for row in values)
    info = CameraInfo(width=width, height=height)
    info.k = [2., 0., 1., 0., 4., 1., 0., 0., 1.]
    return image, info


@pytest.mark.parametrize("big", [False, True])
def test_mm_projection_with_padding_and_subsampling(big):
    image, info = make_image([[1000, 0, 2000], [0, 1500, 0], [0, 0, 500]], big=big)
    expected = [[-0.5, -0.25, 1.0], [1., -0.5, 2.], [0., 0., 1.5], [0.25, 0.125, 0.5]]
    np.testing.assert_allclose(image_to_xyz(image, info), expected)
    np.testing.assert_allclose(image_to_xyz(image, info, stride=2), np.delete(expected, 2, 0))


@pytest.mark.parametrize("big", [False, True])
def test_metric_rectified_projection_skips_invalid_depth(big):
    image, info = make_image([[np.nan, 0., 1.5], [np.inf, -1., 2.0]], "32FC1", big)
    info.p = [3., 0., 0., 0., 0., 2., 0., 0., 0., 0., 1., 0.]
    np.testing.assert_allclose(image_to_xyz(image, info), [[1., 0., 1.5], [4 / 3, 1., 2.]])
    empty, info = make_image([[0]])
    assert image_to_xyz(empty, info).shape == (0, 3)


def test_reject_invalid_image_or_intrinsics():
    image, info = make_image([[500, 1000]])
    with pytest.raises(ValueError):
        image_to_xyz(image, info, stride=0)
    for obj, name, value in (
        (image, "encoding", "mono8"), (image, "step", 2), (image, "data", b""),
        (info, "height", 2), (info, "k", [0.] * 9), (info, "p", [math.nan] * 12)
    ):
        previous = getattr(obj, name)
        setattr(obj, name, value)
        with pytest.raises(ValueError):
            image_to_xyz(image, info)
        setattr(obj, name, previous)


def test_official_extrinsics_and_optical_axes():
    link = d435_transform()
    optical = d435_transform(optical=True)
    np.testing.assert_allclose(link[:3, 3], [0.0576235, 0.01753, 0.42987])
    np.testing.assert_allclose(optical[:, 3], link[:, 3])
    np.testing.assert_allclose(optical[:, 0], -link[:, 1])
    np.testing.assert_allclose(optical[:, 1], -link[:, 2])
    np.testing.assert_allclose(optical[:, 2], link[:, 0])
    pitch = 0.8307767239493009
    np.testing.assert_allclose(optical[:3, 2], [math.cos(pitch), 0., -math.sin(pitch)])
    with pytest.raises(ValueError):
        d435_transform(rpy=(0., math.nan, 0.))


def test_invalid_range_self_returns_and_duplicate_outliers():
    def patch(x, z, y=0.0):
        return np.array([[x, y + dy, z] for dy in (-0.03, 0., 0.03)])

    visible = np.vstack([patch(0.30, 0.08), patch(0.75, -0.25), patch(1.2, 0.)])
    points = np.vstack([visible, visible, patch(0.20, 0.08), patch(0.12, 0.97, 0.30),
                        patch(4., 0.), [[1., 0., 0.65]] * 10,
                        [np.nan, 0., 0.], [0., np.inf, 0.]])
    np.testing.assert_allclose(filter_points(points), visible)
    assert filter_points([]).shape == (0, 3)
    assert filter_points([[1., 0., 0.]]).shape == (0, 3)
    assert filter_points(points, DepthConfig(min_neighbors=0)).shape == (len(visible) + 1, 3)


def test_projection_then_filtering_keeps_surface_and_discards_flying_pixel():
    image, info = make_image([[1000, 1000, 1000], [1000, 1750, 1000], [1000, 1000, 1000]])
    info.k[[0, 4]] = 30.
    optical = image_to_xyz(image, info)
    transform = d435_transform(optical=True)
    base = optical @ transform[:3, :3].T + transform[:3, 3] + [0., 0., 0.75]
    clean = filter_points(base)
    assert len(clean) == 8
    assert np.max(clean[:, 0]) < 0.8


@pytest.mark.parametrize("kwargs", [
    {"voxel_size": 0.}, {"outlier_radius": math.inf}, {"min_neighbors": -1},
    {"body_y": math.nan}, {"foot_x": -0.1},
])
def test_invalid_filter_config(kwargs):
    with pytest.raises(ValueError):
        DepthConfig(**kwargs)


def test_self_mask_and_range_reference_follow_feet_preserving_measured_z():
    points = np.array([[0.20, 0.30, 0.40], [2.97, 0., 0.50], [0.2, 0., 0.4]])
    config = DepthConfig(min_neighbors=0)
    assert not len(filter_points(points, config))
    clean = filter_points(points, config, foot_z=0.4)
    np.testing.assert_allclose(clean, points[:2])
