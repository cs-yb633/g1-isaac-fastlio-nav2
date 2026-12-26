"""XYZ transport shared by the two perception nodes."""

import numpy as np
from sensor_msgs.msg import PointCloud2, PointField


def read_xyz(msg: PointCloud2) -> np.ndarray:
    """Decode organized or unorganized clouds, including row padding and extra fields."""
    width, height = msg.width, msg.height
    if (not height or msg.point_step < 12 or msg.row_step < width * msg.point_step
            or len(msg.data) != height * msg.row_step):
        raise ValueError("invalid PointCloud2 dimensions or data length")

    endian = ">" if msg.is_bigendian else "<"
    formats = {PointField.FLOAT32: endian + "f4", PointField.FLOAT64: endian + "f8"}
    fields = {f.name: f for f in msg.fields}
    xyz = np.empty((height, width, 3), dtype=np.float32)
    for i, axis in enumerate("xyz"):
        f = fields.get(axis)
        if f is None or f.datatype not in formats or f.count != 1:
            raise ValueError("expected scalar float x, y, z fields")
        dtype = np.dtype(formats[f.datatype])
        if f.offset + dtype.itemsize > msg.point_step:
            raise ValueError("XYZ field exceeds point_step")
        if width:
            xyz[:, :, i] = np.ndarray(
                (height, width), buffer=msg.data, dtype=dtype, offset=f.offset,
                strides=(msg.row_step, msg.point_step),
            )
    xyz = xyz.reshape(-1, 3)
    finite = np.isfinite(xyz).all(axis=1)
    if len(xyz) and not finite.any():
        raise ValueError("no finite points in non-empty cloud")
    return xyz if finite.all() else xyz[finite]


def make_cloud(points: np.ndarray, stamp, frame_id: str) -> PointCloud2:
    """Pack finite XYZ points, retaining the acquisition time even for a clear scene."""
    xyz = np.asarray(points, dtype="<f4").reshape(-1, 3)
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height, msg.width = 1, len(xyz)
    msg.fields = [
        PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, name in enumerate("xyz")
    ]
    msg.is_bigendian = False
    msg.is_dense = True
    msg.point_step = 12
    msg.row_step = 12 * len(xyz)
    msg.data = xyz.tobytes()
    return msg
