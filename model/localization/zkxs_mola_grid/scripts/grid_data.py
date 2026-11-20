import math
from dataclasses import dataclass

import numpy as np
from sensor_msgs.msg import PointField


MAX_DIMENSION = 2048
UNKNOWN, FREE, OCCUPIED = -1, 0, 100


@dataclass(frozen=True)
class Geometry:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float

    def validate(self):
        if (type(self.width) is not int or type(self.height) is not int
                or not 1 <= self.width <= MAX_DIMENSION or not 1 <= self.height <= MAX_DIMENSION):
            raise ValueError(f'Grid width and height must be between 1 and {MAX_DIMENSION} cells')
        if (not all(math.isfinite(v) for v in (self.resolution, self.origin_x, self.origin_y))
                or self.resolution <= 0):
            raise ValueError('Grid resolution must be positive and grid geometry must be finite')


@dataclass(frozen=True)
class ScanLimits:
    min_height: float
    max_height: float
    min_range: float
    marking_range: float
    clearing_range: float
    max_points: int
    max_rays: int

    def validate(self):
        distances = self.min_range, self.marking_range, self.clearing_range
        if (not all(math.isfinite(v) for v in (self.min_height, self.max_height, *distances))
                or self.min_height > self.max_height
                or not 0 <= self.min_range < min(self.marking_range, self.clearing_range)
                or not 1 <= self.max_points <= 200000 or not 1 <= self.max_rays <= 8192):
            raise ValueError('Invalid height, range, point limit, or ray limit')


def read_xyz(message, max_points):
    """Read XYZ from a bounded sample, including clouds with row padding."""
    count = message.height * message.width
    if count == 0:
        return np.empty((0, 3))
    if (not message.point_step or message.row_step < message.width * message.point_step
            or len(message.data) < message.row_step * message.height):
        raise ValueError('Invalid PointCloud2 strides or data length')
    names = ['x', 'y', 'z']
    fields = {field.name: field for field in message.fields if field.name in names}
    sizes = {PointField.FLOAT32: 4, PointField.FLOAT64: 8}
    formats, offsets = [], []
    for name in names:
        field = fields.get(name)
        if (field is None or field.count != 1 or field.datatype not in sizes
                or field.offset + sizes[field.datatype] > message.point_step):
            raise ValueError(f'PointCloud2 requires a valid floating-point {name} field')
        formats.append(('>' if message.is_bigendian else '<') + f'f{sizes[field.datatype]}')
        offsets.append(field.offset)
    dtype = np.dtype(dict(names=names, formats=formats, offsets=offsets, itemsize=message.point_step))
    records = np.ndarray(
        (message.height, message.width), dtype=dtype, buffer=message.data,
        strides=(message.row_step, message.point_step),
    )
    indices = np.arange(0, count, (count + max_points - 1) // max_points)
    sample = records[indices // message.width, indices % message.width]
    return np.column_stack([sample[name] for name in names]).astype(np.float64, copy=False)


def transform_points(points, transform):
    position = transform.translation
    rotation = transform.rotation
    quaternion = np.array([rotation.x, rotation.y, rotation.z, rotation.w], dtype=float)
    norm = np.linalg.norm(quaternion)
    offset = np.array([position.x, position.y, position.z], dtype=float)
    if norm == 0 or not np.isfinite(norm) or not np.isfinite(offset).all():
        raise ValueError('Invalid TF translation or quaternion')
    quaternion /= norm
    axis, scalar = quaternion[:3], quaternion[3]
    cross = 2 * np.cross(axis, points)
    return points + scalar * cross + np.cross(axis, cross) + offset


def scan_evidence(geometry, limits, origin, points):
    """Return free and occupied flat indices without mutating the current grid."""
    empty = np.empty(0, dtype=np.intp)
    grid_size = np.array([geometry.width, geometry.height])
    grid_origin = np.array([geometry.origin_x, geometry.origin_y])
    origin = np.asarray(origin, dtype=np.float64)
    start = (origin[:2] - grid_origin) / geometry.resolution
    if not np.isfinite(start).all() or (start < 0).any() or (start >= grid_size).any():
        return empty, empty
    start_cell = np.floor(start).astype(np.intp)
    valid = (np.isfinite(points).all(axis=1) & (points[:, 2] >= limits.min_height)
             & (points[:, 2] <= limits.max_height))
    delta = points[valid, :2] - origin[:2]
    distance = np.hypot(delta[:, 0], delta[:, 1])
    valid = ((distance > 0) & (distance >= limits.min_range)
             & (distance <= max(limits.marking_range, limits.clearing_range)))
    delta, distance = delta[valid], distance[valid]
    if not len(distance):
        return empty, empty

    delta /= geometry.resolution
    endpoints = start + delta
    inside = (endpoints >= 0).all(axis=1) & (endpoints < grid_size).all(axis=1)
    hits = np.floor(endpoints[inside]).astype(np.intp)
    hit_indices = hits[:, 1] * geometry.width + hits[:, 0]
    occupied = np.zeros(geometry.width * geometry.height, dtype=bool)
    occupied[hit_indices[distance[inside] <= limits.marking_range]] = True
    # Every real return blocks clearing, including returns outside marking_range.
    # A ray clipped to the clearing radius or map boundary remains open at its clipped end.
    blocked = np.zeros_like(occupied)
    blocked[hit_indices] = True

    # Clip rays to their clearing range and to the fixed map rectangle.
    scale = np.minimum(1.0, limits.clearing_range / distance)
    for axis in range(2):
        steps = delta[:, axis]
        boundary = np.where(steps < 0, 0, grid_size[axis])
        crossing = np.full(len(steps), np.inf)
        np.divide(boundary - start[axis], steps, out=crossing, where=steps != 0)
        scale = np.minimum(scale, crossing)
    ray_ends = np.clip(np.floor(start + delta * scale[:, None]), 0, grid_size - 1).astype(np.intp)
    ray_ends = np.unique(ray_ends, axis=0)
    ray_ends = ray_ends[::(len(ray_ends) + limits.max_rays - 1) // limits.max_rays]

    # Rasterize the ray per major-axis cell step and stop at same-scan hits.
    ray_delta = ray_ends - start_cell
    steps = np.max(np.abs(ray_delta), axis=1)
    direction = ray_delta / np.maximum(steps, 1)[:, None]
    live = np.arange(len(steps))
    cleared = np.zeros_like(occupied)
    for step in range(int(steps.max()) + 1):
        live = live[steps[live] >= step]
        if not len(live):
            break
        cells = start_cell + np.rint(direction[live] * step).astype(np.intp)
        indices = cells[:, 1] * geometry.width + cells[:, 0]
        visible = ~blocked[indices]
        cleared[indices[visible]] = True
        live = live[visible]
    return np.flatnonzero(cleared), np.flatnonzero(occupied)
