import numpy as np
import pytest
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField

from g1_nav_perception.ros_cloud import make_cloud, read_xyz


def test_organized_big_endian_row_padding_and_extra_fields():
    msg = PointCloud2(height=2, width=2, point_step=16, row_step=36, is_bigendian=True)
    msg.fields = [
        PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, name in enumerate(("z", "x", "intensity", "y"))
    ]
    rows = np.array([[[3, 1, 4, 2], [6, 4, 0, 5]],
                     [[np.nan, 0, 1, 0], [9, 7, 0, 8]]], dtype=">f4")
    msg.data = b"".join(row.tobytes() + b"junk" for row in rows)
    np.testing.assert_array_equal(read_xyz(msg), np.arange(1, 10).reshape(3, 3))
    msg.data = msg.data[:-4]
    with pytest.raises(ValueError):
        read_xyz(msg)


def test_clear_scene_has_valid_xyz_layout_and_original_timestamp():
    stamp = Time(seconds=10).to_msg()
    msg = make_cloud([], stamp, "base_footprint")
    assert msg.header.stamp == stamp
    assert msg.width == msg.row_step == 0
    assert read_xyz(msg).shape == (0, 3)
    msg.fields[1].offset = 13
    with pytest.raises(ValueError):
        read_xyz(msg)
    msg.fields = []
    with pytest.raises(ValueError):
        read_xyz(msg)
