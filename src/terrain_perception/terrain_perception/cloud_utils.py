"""Conversion helpers between NumPy arrays and ROS 2 messages.

ROS message imports are intentionally performed inside the conversion functions
so that the pure-NumPy terrain pipeline can be imported and unit-tested even
when a ROS 2 environment is not sourced.
"""

from typing import Optional

import numpy as np

# PointField datatype constants from sensor_msgs/msg/PointField
_DATATYPE_TO_DTYPE = {
    1: np.int8,
    2: np.uint8,
    3: np.int16,
    4: np.uint16,
    5: np.int32,
    6: np.uint32,
    7: np.float32,
    8: np.float64,
}


def pointcloud2_to_xyz(msg) -> np.ndarray:
    """Convert a ``sensor_msgs/msg/PointCloud2`` message to an ``(N, 3)`` float32 array.

    Handles arbitrary ``point_step``, field offsets, endianness, and padding.
    """
    n_points = int(msg.width) * int(msg.height)
    if n_points == 0 or len(msg.data) == 0:
        return np.empty((0, 3), dtype=np.float32)

    fields = {field.name: field for field in msg.fields}
    for name in ('x', 'y', 'z'):
        if name not in fields:
            raise ValueError(f"PointCloud2 is missing required field '{name}'")

    endian = '>' if msg.is_bigendian else '<'
    names = []
    formats = []
    offsets = []
    for axis in ('x', 'y', 'z'):
        field = fields[axis]
        base_dtype = np.dtype(_DATATYPE_TO_DTYPE[field.datatype]).newbyteorder(endian)
        names.append(axis)
        formats.append(base_dtype)
        offsets.append(field.offset)

    struct_dtype = np.dtype(
        {'names': names, 'formats': formats, 'offsets': offsets, 'itemsize': msg.point_step}
    )

    buffer = memoryview(msg.data)
    row_step = int(msg.row_step)
    expected_row_bytes = int(msg.width) * int(msg.point_step)

    if int(msg.height) == 1 or row_step == expected_row_bytes:
        arr = np.frombuffer(buffer, dtype=struct_dtype, count=n_points)
    else:
        rows = [
            np.frombuffer(
                buffer,
                dtype=struct_dtype,
                count=int(msg.width),
                offset=row * row_step,
            )
            for row in range(int(msg.height))
        ]
        arr = np.concatenate(rows)

    xyz = np.empty((arr.shape[0], 3), dtype=np.float32)
    xyz[:, 0] = arr['x']
    xyz[:, 1] = arr['y']
    xyz[:, 2] = arr['z']
    return xyz


def xyz_to_pointcloud2(points: np.ndarray, header, frame_id: Optional[str] = None):
    """Convert an ``(N, 3)`` array into a dense ``sensor_msgs/msg/PointCloud2`` message."""
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import Header

    pts = np.asarray(points, dtype=np.float32)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError(f'Expected points with shape (N, 3), got {pts.shape}')

    out_header = Header()
    out_header.stamp = header.stamp
    out_header.frame_id = frame_id if frame_id is not None else header.frame_id

    msg = PointCloud2()
    msg.header = out_header
    msg.height = 1
    msg.width = int(pts.shape[0])
    msg.is_bigendian = False
    msg.is_dense = bool(np.all(np.isfinite(pts)))
    msg.point_step = 12
    msg.row_step = msg.point_step * msg.width
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.data = pts.tobytes()
    return msg


def transform_points(
    points: np.ndarray,
    translation: np.ndarray,
    quaternion_xyzw: np.ndarray,
) -> np.ndarray:
    """Apply a rigid 3D transform ``(t, q=[x, y, z, w])`` to an ``(N, 3)`` point cloud."""
    pts = np.asarray(points, dtype=np.float64)
    if pts.shape[0] == 0:
        return pts.astype(np.float32)

    x, y, z, w = [float(v) for v in quaternion_xyzw]
    norm = np.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0.0:
        raise ValueError('Quaternion norm must be non-zero')
    x, y, z, w = x / norm, y / norm, z / norm, w / norm

    rot = np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )
    t = np.asarray(translation, dtype=np.float64).reshape(1, 3)
    return (pts @ rot.T + t).astype(np.float32)


def array_to_occupancy_grid(
    grid: np.ndarray,
    resolution: float,
    origin_x: float,
    origin_y: float,
    stamp,
    frame_id: str,
):
    """Wrap an ``(H, W)`` int8 grid (values in ``[-1, 100]``) as an ``OccupancyGrid``."""
    from nav_msgs.msg import OccupancyGrid

    arr = np.asarray(grid, dtype=np.int8)
    if arr.ndim != 2:
        raise ValueError(f'Expected 2D grid, got shape {arr.shape}')

    msg = OccupancyGrid()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.info.map_load_time = stamp
    msg.info.resolution = float(resolution)
    msg.info.height = int(arr.shape[0])
    msg.info.width = int(arr.shape[1])
    msg.info.origin.position.x = float(origin_x)
    msg.info.origin.position.y = float(origin_y)
    msg.info.origin.position.z = 0.0
    msg.info.origin.orientation.x = 0.0
    msg.info.origin.orientation.y = 0.0
    msg.info.origin.orientation.z = 0.0
    msg.info.origin.orientation.w = 1.0
    # OccupancyGrid data is row-major starting at (origin_x, origin_y).
    msg.data = arr.ravel().tolist()
    return msg


def scalar_grid_to_cost(
    grid: np.ndarray,
    valid_mask: np.ndarray,
    vmin: Optional[float] = None,
    vmax: Optional[float] = None,
) -> np.ndarray:
    """Scale a floating-point 2D grid into ``int8`` ``[0, 100]`` with ``-1`` for unknown."""
    out = np.full(grid.shape, -1, dtype=np.int8)
    mask = np.asarray(valid_mask, dtype=bool) & np.isfinite(grid)
    if not np.any(mask):
        return out

    vals = grid[mask].astype(np.float64)
    lo = float(np.min(vals)) if vmin is None else float(vmin)
    hi = float(np.max(vals)) if vmax is None else float(vmax)
    if hi <= lo:
        out[mask] = 0
        return out

    scaled = np.clip((vals - lo) / (hi - lo), 0.0, 1.0) * 100.0
    out[mask] = np.rint(scaled).astype(np.int8)
    return out
