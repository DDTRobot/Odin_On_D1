"""Persistent 2D occupancy grid built from filtered point clouds.

The mapping core has no ROS imports so point projection and map serialization
can be tested independently from a running robot.
"""

import math
import os
import re
import tempfile
import threading
import time

import numpy as np

from web_console.core import occupancy_to_png


GRID_NAME_RE = re.compile(r"^[A-Za-z0-9_][A-Za-z0-9_-]{0,63}$")
FREE_LOG_ODDS = -0.40
OCCUPIED_LOG_ODDS = 0.90
FREE_THRESHOLD = -0.70
OCCUPIED_THRESHOLD = 0.60
MIN_LOG_ODDS = -4.0
MAX_LOG_ODDS = 3.5
DEFAULT_RESOLUTION = 0.10  # metres per occupancy-grid cell
TILE_SIZE = 256
PREVIEW_SIZE = 1024
MIN_EXPORT_CELL_LIMIT = 64_000_000
EXPORT_STRIPE_BYTES = 1024 * 1024


def validate_map_name(name):
    name = str(name or "").strip()
    if not GRID_NAME_RE.fullmatch(name):
        raise ValueError("地图名只能包含字母、数字、下划线和短横线，长度 1-64")
    return name


def filter_points(points, min_height, max_height, min_range=0.05, max_range=30.0):
    """Filter Nx3 points in the height-reference frame."""
    xyz = np.asarray(points, dtype=np.float32).reshape((-1, 3))
    if len(xyz) == 0:
        return xyz
    finite = np.isfinite(xyz).all(axis=1)
    z = xyz[:, 2]
    radius = np.hypot(xyz[:, 0], xyz[:, 1])
    keep = finite & (z >= float(min_height)) & (z <= float(max_height))
    if min_range is not None:
        keep &= radius >= float(min_range)
    if max_range is not None:
        keep &= radius <= float(max_range)
    return xyz[keep]


def transform_points(points, matrix):
    """Apply a 4x4 homogeneous transform to Nx3 points."""
    xyz = np.asarray(points, dtype=np.float32).reshape((-1, 3))
    matrix = np.asarray(matrix, dtype=np.float32).reshape((4, 4))
    if len(xyz) == 0:
        return xyz
    homogeneous = np.column_stack((xyz, np.ones(len(xyz), dtype=np.float32)))
    transformed = homogeneous @ matrix.T
    return transformed[:, :3]


def transform_to_matrix(transform):
    """Convert a ROS Transform-like translation/quaternion into a 4x4 matrix."""
    translation = transform.translation
    rotation = transform.rotation
    x, y, z, w = (float(rotation.x), float(rotation.y),
                  float(rotation.z), float(rotation.w))
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError("TF 四元数无效（模长为 0）")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    matrix = np.eye(4, dtype=np.float32)
    matrix[:3, :3] = np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ], dtype=np.float32)
    matrix[:3, 3] = (
        float(translation.x), float(translation.y), float(translation.z))
    return matrix


def _atomic_write(path, data):
    directory = os.path.dirname(path)
    fd, tmp_path = tempfile.mkstemp(prefix=".live-map-", dir=directory)
    try:
        with os.fdopen(fd, "wb") as fh:
            if callable(data):
                data(fh)
            else:
                fh.write(data)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp_path, path)
    except Exception:
        try:
            os.unlink(tmp_path)
        except OSError:
            pass
        raise


class LiveGrid:
    """Sparse world-aligned tiles with bounded previews and streaming PGM export."""

    def __init__(self, resolution=DEFAULT_RESOLUTION, initial_size_m=20.0, max_cells=4_000_000,
                 min_height=-0.4, max_height=0.3, min_range=0.05, max_range=30.0,
                 cloud_topic="/odin1/cloud_slam", height_frame="odin1_base_link",
                 map_frame="map"):
        self.resolution = max(0.01, float(resolution))
        self.initial_size_m = max(self.resolution * 10.0, float(initial_size_m))
        self.max_cells = max(10_000, int(max_cells))
        # Keep small configured budgets usable by shrinking the tile if necessary.
        self.tile_size = min(TILE_SIZE, 1 << ((self.max_cells.bit_length() - 1) // 2))
        self.max_tiles = self.max_cells // self.tile_size**2
        self.max_export_cells = max(MIN_EXPORT_CELL_LIMIT, self.max_cells)
        self.min_height = float(min_height)
        self.max_height = float(max_height)
        self.min_range = float(min_range)
        self.max_range = float(max_range)
        self.cloud_topic = str(cloud_topic)
        self.height_frame = str(height_frame)
        self.map_frame = str(map_frame)

        self._lock = threading.RLock()
        self._tiles = {}
        self._bounds = None  # (inclusive x/y min, exclusive x/y max), in world cells
        self._sensor_cell = None
        self._enabled = False
        self._available = False
        self._generation = 0
        self._published_generation = -1
        self._updates = 0
        self._points_seen = 0
        self._points_used = 0
        self._last_update = 0.0
        self._last_error = ""
        self._last_saved = None

    def set_available(self, available):
        with self._lock:
            self._available = bool(available)
            if not available:
                self._enabled = False

    def set_enabled(self, enabled, clear=False):
        with self._lock:
            self._available = True
            if clear:
                self._clear_locked()
            self._enabled = bool(enabled)
            self._last_error = ""
            return self._status_locked()

    def clear(self):
        with self._lock:
            self._clear_locked()
            return self._status_locked()

    def _clear_locked(self):
        self._tiles.clear()
        self._bounds = None
        self._sensor_cell = None
        self._generation += 1
        self._published_generation = -1
        self._updates = 0
        self._points_seen = 0
        self._points_used = 0
        self._last_update = 0.0
        self._last_error = ""

    def set_error(self, error):
        with self._lock:
            self._last_error = str(error or "")

    def status(self):
        with self._lock:
            return self._status_locked()

    def _status_locked(self):
        now = time.time()
        x0, y0, x1, y1 = self._bounds or (0, 0, 0, 0)
        return {
            "available": self._available,
            "enabled": self._enabled,
            "has_map": bool(self._tiles),
            "generation": self._generation,
            "width": x1 - x0,
            "height": y1 - y0,
            "resolution": self.resolution,
            "origin": {"x": x0 * self.resolution, "y": y0 * self.resolution},
            "tile_size": self.tile_size,
            "tiles": len(self._tiles),
            "max_tiles": self.max_tiles,
            "allocated_cells": len(self._tiles) * self.tile_size**2,
            "preview_cropped": x1 - x0 > PREVIEW_SIZE or y1 - y0 > PREVIEW_SIZE,
            "updates": self._updates,
            "points_seen": self._points_seen,
            "points_used": self._points_used,
            "last_update_age_sec": (round(max(0.0, now - self._last_update), 3)
                                    if self._last_update else None),
            "cloud_topic": self.cloud_topic,
            "height_frame": self.height_frame,
            "map_frame": self.map_frame,
            "min_height": self.min_height,
            "max_height": self.max_height,
            "max_range": self.max_range,
            "last_error": self._last_error,
            "last_saved": self._last_saved,
        }

    def update(self, points_map, sensor_origin_map):
        """Fuse one filtered cloud in map coordinates."""
        points = np.asarray(points_map, dtype=np.float32).reshape((-1, 3))
        if len(points) == 0:
            return {"points_used": 0, "generation": self._generation}
        origin = np.asarray(sensor_origin_map, dtype=np.float32).reshape(3)

        with self._lock:
            if not self._enabled:
                return {"points_used": 0, "generation": self._generation}
            if not np.isfinite(origin).all():
                self._last_error = "传感器原点无效"
                return {"points_used": 0, "generation": self._generation, "error": self._last_error}
            finite = np.isfinite(points).all(axis=1)
            points = points[finite]
            self._points_seen += int(len(points))
            if len(points) == 0:
                return {"points_used": 0, "generation": self._generation}

            points_xy = np.floor(points[:, :2].astype(np.float64) / self.resolution)
            sensor_xy = np.floor(origin[:2].astype(np.float64) / self.resolution)
            # Reject invalid world coordinates before conversion to integer indices.
            if max(np.abs(points_xy).max(), np.abs(sensor_xy).max()) >= 2**52:
                self._last_error = "点云坐标超出栅格索引范围"
                return {"points_used": 0, "generation": self._generation, "error": self._last_error}
            hits = np.unique(points_xy.astype(np.int64), axis=0)
            sensor = tuple(map(int, sensor_xy))
            bounds = self._coverage_bounds(hits, sensor)
            x0, y0, x1, y1 = bounds
            masks = None
            if (x1 - x0) * (y1 - y0) <= self.max_export_cells:
                masks = self._frame_masks(hits, sensor, bounds)
            if masks is None:
                self._last_error = "实时地图达到分块内存或导出尺寸上限，未融合本帧"
                return {"points_used": 0, "generation": self._generation, "error": self._last_error}

            free_count = 0
            for key, mask in masks.items():
                tile = self._tiles.get(key)
                if tile is None:
                    tile = self._tiles[key] = np.zeros((self.tile_size, self.tile_size), dtype=np.float32)
                flat = tile.ravel()
                free = (mask & 1) != 0
                occupied = (mask & 2) != 0
                flat[free] = np.clip(flat[free] + FREE_LOG_ODDS, MIN_LOG_ODDS, MAX_LOG_ODDS)
                flat[occupied] = np.clip(flat[occupied] + OCCUPIED_LOG_ODDS, MIN_LOG_ODDS, MAX_LOG_ODDS)
                free_count += np.count_nonzero(free)

            self._bounds = bounds
            self._sensor_cell = sensor
            self._updates += 1
            self._points_used += int(len(points))
            self._last_update = time.time()
            self._generation += 1
            self._last_error = ""
            return {
                "points_used": int(len(points)),
                "occupied_cells": len(hits),
                "free_cells": free_count,
                "generation": self._generation,
            }

    def _coverage_bounds(self, hits, sensor):
        """Preserve export padding without allocating storage for unobserved space."""
        sx, sy = sensor
        x0, y0 = np.minimum(hits.min(axis=0), sensor).tolist()
        x1, y1 = np.maximum(hits.max(axis=0), sensor).tolist()
        if self._bounds is None:
            half = max(32, math.ceil(self.initial_size_m / self.resolution)) // 2
            return min(x0, sx - half), min(y0, sy - half), max(x1, sx + half) + 1, max(y1, sy + half) + 1
        bx0, by0, bx1, by1 = self._bounds
        if bx0 <= x0 and by0 <= y0 and x1 < bx1 and y1 < by1:
            return self._bounds
        pad = max(4, math.ceil(self.initial_size_m / self.resolution / 8.0))
        return min(bx0, x0 - pad), min(by0, y0 - pad), max(bx1, x1 + pad + 1), max(by1, y1 + pad + 1)

    def _frame_masks(self, hits, sensor, bounds):
        """Accumulate one bit per observation type per cell, without retaining rays."""
        size = self.tile_size
        x0, y0 = bounds[:2]
        tx0 = x0 // size
        ty0 = y0 // size
        tile_columns = (bounds[2] - 1) // size - tx0 + 1
        masks = {}
        new_tiles = 0

        def mark(xs, ys, bit):
            nonlocal new_tiles
            if not len(xs):
                return True
            txs, cols = np.divmod(xs + x0, size)
            tys, rows = np.divmod(ys + y0, size)
            keys = (tys - ty0) * tile_columns + txs - tx0
            order = np.argsort(keys)
            keys = keys[order]
            local = (rows * size + cols)[order]
            boundaries = np.r_[0, np.flatnonzero(keys[1:] != keys[:-1]) + 1, len(keys)]
            for first, end in zip(boundaries[:-1], boundaries[1:]):
                ty, tx = divmod(int(keys[first]), tile_columns)
                key = (tx + tx0, ty + ty0)
                mask = masks.get(key)
                if mask is None:
                    if key not in self._tiles:
                        new_tiles += 1
                        if len(self._tiles) + new_tiles > self.max_tiles:
                            return False
                    mask = masks[key] = np.zeros(size**2, dtype=np.uint8)
                # Inputs may repeat, but every index in this batch gets the same bit.
                mask[local[first:end]] |= bit
            return True

        start = np.asarray(sensor, dtype=np.int64) - (x0, y0)
        deltas = hits - sensor
        steps = np.max(np.abs(deltas), axis=1)
        # Also bound a batch when a ray is long (e.g. finer resolutions).
        for begin in range(0, len(hits), 128):
            delta = deltas[begin:begin + 128]
            count = steps[begin:begin + 128]
            longest = int(count.max())
            if not mark(start[0] + delta[:, 0], start[1] + delta[:, 1], 2):
                return None
            if not longest:
                continue
            for offset in range(0, longest, 512):
                distance = np.arange(offset, min(offset + 512, longest))
                valid = distance[None, :] < count[:, None]
                # Normalize each ray to its own length before rounding.
                fraction = np.divide(distance[None, :], count[:, None],
                                     out=np.zeros(valid.shape, dtype=np.float64), where=valid)
                xs = np.rint(start[0] + delta[:, 0:1] * fraction).astype(np.int64)
                ys = np.rint(start[1] + delta[:, 1:2] * fraction).astype(np.int64)
                if not mark(xs[valid], ys[valid], 1):
                    return None
        return masks

    def _render(self, bounds, pgm=False):
        """Materialize just the requested rectangle (ROS row 0 is at the bottom)."""
        x0, y0, x1, y1 = bounds
        size = self.tile_size
        pixels = np.full((y1 - y0, x1 - x0), 205 if pgm else -1,
                         dtype=np.uint8 if pgm else np.int8)
        for (tx, ty), tile in self._tiles.items():
            left, bottom = tx * size, ty * size
            ax, ay = max(x0, left), max(y0, bottom)
            bx, by = min(x1, left + size), min(y1, bottom + size)
            if ax >= bx or ay >= by:
                continue
            view = tile[ay - bottom:by - bottom, ax - left:bx - left]
            target = pixels[ay - y0:by - y0, ax - x0:bx - x0]
            target[view >= OCCUPIED_THRESHOLD] = 0 if pgm else 100
            target[view <= FREE_THRESHOLD] = 254 if pgm else 0
        return pixels

    def occupancy(self):
        snapshot = self.occupancy_snapshot()
        return None if snapshot is None else snapshot[1:]

    def occupancy_snapshot(self, preview=False):
        """Build a dense snapshot; use preview=True in continuous publishers."""
        with self._lock:
            if self._bounds is None:
                return None
            x0, y0, x1, y1 = self._bounds
            if preview:
                width, height = min(PREVIEW_SIZE, x1 - x0), min(PREVIEW_SIZE, y1 - y0)
                sx, sy = self._sensor_cell
                x0 = min(max(x0, sx - width // 2), x1 - width)
                y0 = min(max(y0, sy - height // 2), y1 - height)
                x1, y1 = x0 + width, y0 + height
            cells = self._render((x0, y0, x1, y1))
            return (self._generation, x1 - x0, y1 - y0, self.resolution,
                    x0 * self.resolution, y0 * self.resolution, cells)

    def map_packet(self):
        with self._lock:
            snapshot = self.occupancy_snapshot(preview=True)
            if snapshot is None:
                return None
            cropped = self._status_locked()["preview_cropped"]
        generation, width, height, resolution, origin_x, origin_y, cells = snapshot
        return {
            "width": width,
            "height": height,
            "resolution": resolution,
            "origin": {"x": origin_x, "y": origin_y},
            "png": occupancy_to_png(cells.ravel(), width, height),
            "preview_cropped": cropped,
            "generation": generation,
        }

    def needs_publish(self):
        with self._lock:
            return bool(self._tiles) and self._generation != self._published_generation

    def mark_published(self, generation):
        with self._lock:
            self._published_generation = int(generation)

    def save(self, maps_dir, name):
        name = validate_map_name(name)
        os.makedirs(maps_dir, exist_ok=True)
        pgm_path = os.path.join(maps_dir, name + ".pgm")
        yaml_path = os.path.join(maps_dir, name + ".yaml")
        # Hold the grid lock so every stripe comes from the same generation.
        with self._lock:
            if self._bounds is None:
                raise ValueError("实时地图为空，不能保存")
            x0, y0, x1, y1 = self._bounds
            width, height = x1 - x0, y1 - y0
            resolution = self.resolution
            origin_x, origin_y = x0 * resolution, y0 * resolution
            rows = max(1, EXPORT_STRIPE_BYTES // width)

            def write_pgm(fh):
                fh.write(f"P5\n{width} {height}\n255\n".encode("ascii"))
                for top in range(y1, y0, -rows):
                    stripe = self._render((x0, max(y0, top - rows), x1, top), pgm=True)
                    fh.write(stripe[::-1].tobytes())

            _atomic_write(pgm_path, write_pgm)
            yaml_text = (
                "image: {name}.pgm\n"
                "mode: trinary\n"
                "resolution: {resolution:.6f}\n"
                "origin: [{origin_x:.6f}, {origin_y:.6f}, 0.0]\n"
                "negate: 0\n"
                "occupied_thresh: 0.65\n"
                "free_thresh: 0.196\n"
            ).format(name=name, resolution=resolution, origin_x=origin_x, origin_y=origin_y)
            _atomic_write(yaml_path, yaml_text.encode("ascii"))
            saved = {
                "name": name,
                "pgm": pgm_path,
                "yaml": yaml_path,
                "width": width,
                "height": height,
                "resolution": resolution,
                "origin": {"x": origin_x, "y": origin_y},
                "saved_at": time.time(),
            }
            self._last_saved = saved
        return saved
