"""LiDAR scan timing shared by the buffer handlers (no ROS).

    fov_crop_box(width, height, fov)   rows/columns the crop nodes keep
    scan_fov_time_offset(cloud, box)   when the sweep crossed that box
    ScanOffset                         offset to pair a scan with, and its source

A spinning LiDAR stamps a scan with its start; the camera crop box is swept at
a fixed time after it. Pairing a scan at stamp + that offset compares the
instant the LiDAR measured what the camera sees with the camera's
mid-exposure.
"""
import numpy as np

UINT32 = 6  # sensor_msgs/PointField.UINT32


def fov_crop_box(width, height, fov):
    """Rows/columns the LiDAR crop nodes keep, as (row0, row1, col0, col1),
    half-open. Mirrors PointCloudCropNode (src/pointcloud_crop_node.cpp):
    angular FOV -> pixels with a 360 deg x 45 deg image, int truncation,
    clamping to the image, and the whole image when the bounds are invalid or
    the crop is disabled. fov: dict with the crop node parameter names
    (fov_enabled, fov_use_angular, fov_h_min_deg, ..., fov_col_start, ...)."""
    whole = (0, height, 0, width)
    if not fov.get('fov_enabled', False) or width < 1 or height < 1:
        return whole
    if fov.get('fov_use_angular', False):
        def clamp(v, n):
            return max(0, min(v, n - 1))
        c0 = clamp(int((fov.get('fov_h_min_deg', -45.0) + 180.0) / 360.0 * width), width)
        c1 = clamp(int((fov.get('fov_h_max_deg', 45.0) + 180.0) / 360.0 * width), width)
        r0 = clamp(int((22.5 - fov.get('fov_v_max_deg', 22.5)) / 45.0 * height), height)
        r1 = clamp(int((22.5 - fov.get('fov_v_min_deg', -22.5)) / 45.0 * height), height)
    else:
        c0, c1 = fov.get('fov_col_start', 0), fov.get('fov_col_end', -1)
        r0, r1 = fov.get('fov_row_start', 0), fov.get('fov_row_end', -1)
        c1 = width - 1 if c1 < 0 else c1
        r1 = height - 1 if r1 < 0 else r1
    if c0 >= c1 or r0 >= r1 or c1 >= width or r1 >= height or c0 < 0 or r0 < 0:
        return whole
    return (r0, r1, c0, c1)


def scan_fov_time_offset(cloud, box):
    """When a spinning LiDAR swept the crop box.

    Uses the per-point 't' field of an organized Ouster cloud (uint32, ns since
    header.stamp = scan start) over the points with a return inside box.
    Returns (offset_ns, t_min_ns, t_max_ns, n_points) with offset =
    (t_min + t_max) / 2, the centre of the interval in which the box was
    measured (the LiDAR analogue of a camera's mid-exposure), or None if the
    cloud has no usable 't' or no return in the box."""
    fields = {f.name: f for f in cloud.fields}
    ft = fields.get('t')
    if ft is None or ft.datatype != UINT32:
        return None
    h, w, step, row_step = cloud.height, cloud.width, cloud.point_step, cloud.row_step
    if h < 1 or w < 1 or row_step < w * step or len(cloud.data) < h * row_step:
        return None
    r0, r1, c0, c1 = box
    raw = np.frombuffer(cloud.data, dtype=np.uint8, count=h * row_step).reshape(h, row_step)
    sub = raw[r0:r1, c0 * step:c1 * step].reshape(r1 - r0, c1 - c0, step)
    order = '>' if cloud.is_bigendian else '<'

    def column(f, kind):
        size = np.dtype(kind).itemsize
        return np.ascontiguousarray(sub[:, :, f.offset:f.offset + size]).view(order + kind)[:, :, 0]

    t = column(ft, 'u4')
    fr = fields.get('range')
    if fr is not None and fr.datatype == UINT32:
        valid = column(fr, 'u4') > 0
    elif all(k in fields for k in ('x', 'y', 'z')):
        x, y, z = (column(fields[k], 'f4') for k in ('x', 'y', 'z'))
        with np.errstate(invalid='ignore'):
            valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & ((x * x + y * y + z * z) > 1e-6)
    else:
        valid = np.ones(t.shape, dtype=bool)
    tv = t[valid]
    if tv.size == 0:
        return None
    t_min, t_max = int(tv.min()), int(tv.max())
    return (t_min + t_max) // 2, t_min, t_max, int(tv.size)


class ScanOffset:
    """Offset from a scan's stamp to the instant it is paired at: the scan's
    own measured sweep centre over the crop box, else the last one measured
    (a cloud without usable 't', or an image product whose scan has no
    cloud), else a fixed fallback until the first cloud has been measured."""

    MEASURED = 'measured'
    PREVIOUS = 'previous_scan'
    FALLBACK = 'fallback'

    def __init__(self, fallback_ns):
        self.fallback_ns = int(fallback_ns)
        self.last = None    # scan_fov_time_offset() of the last measured cloud

    def measured(self, result):
        """Record a scan_fov_time_offset() result (None: not measurable)."""
        if result is not None:
            self.last = result

    def choose(self, own_offset_ns=None):
        """(offset_ns, source) for a scan whose own offset is own_offset_ns (None: unknown)."""
        if own_offset_ns is not None:
            return own_offset_ns, self.MEASURED
        if self.last is not None:
            return self.last[0], self.PREVIOUS
        return self.fallback_ns, self.FALLBACK
