#!/usr/bin/env python3
"""ROS-independent map editing, analysis, planning and map-package services.

All in-memory grids use row zero at the SOUTH edge (world +Y goes up).
PGM files use row zero at the NORTH edge; only image I/O flips rows.
"""
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
import heapq
import json
import math
from pathlib import Path
import shutil
import tempfile
import uuid

import numpy as np


@dataclass
class ConversionConfig:
    resolution: float = 0.05
    lidar_height: float = 0.545
    slice_above: float = 1.5
    slice_below: float = 0.2
    padding: float = 1.0
    use_origin_center: bool = True
    occupied_thresh: float = 0.65
    free_thresh: float = 0.196
    max_cells: int = 20_000_000

    def validate(self):
        values = (self.resolution, self.lidar_height, self.slice_above,
                  self.slice_below, self.padding, self.occupied_thresh, self.free_thresh)
        if not all(math.isfinite(v) for v in values):
            raise ValueError('Conversion parameters must be finite')
        if self.resolution <= 0 or self.max_cells < 1:
            raise ValueError('Resolution and maximum cell count must be positive')
        if min(self.lidar_height, self.slice_above, self.slice_below, self.padding) < 0:
            raise ValueError('Height, slice sizes and padding must be nonnegative')
        if not 0 <= self.free_thresh < self.occupied_thresh <= 1:
            raise ValueError('Require 0 <= free_thresh < occupied_thresh <= 1')


@dataclass
class AnalysisConfig:
    robot_radius: float = 0.20
    safety_margin: float = 0.05
    risk_distance: float = 0.80
    risk_weight: float = 4.0

    def validate(self):
        if not all(math.isfinite(v) and v >= 0 for v in asdict(self).values()):
            raise ValueError('Analysis parameters must be finite and nonnegative')


@dataclass
class OccupancyMap:
    grid: np.ndarray
    resolution: float
    origin: tuple
    occupied_thresh: float = 0.65
    free_thresh: float = 0.196
    negate: int = 0

    def __post_init__(self):
        grid = np.asarray(self.grid)
        if grid.ndim != 2 or not grid.size or grid.dtype != np.uint8:
            raise ValueError('Map must be a nonempty 2D uint8 grid')
        if len(self.origin) != 3 or not all(math.isfinite(v) for v in self.origin):
            raise ValueError('Map origin must contain three finite numbers')
        if not math.isfinite(self.resolution) or self.resolution <= 0:
            raise ValueError('Map resolution must be positive and finite')
        if not 0 <= self.free_thresh < self.occupied_thresh <= 1 or self.negate not in (0, 1):
            raise ValueError('Invalid occupancy thresholds or negate flag')
        self.grid = grid.copy()
        self.origin = tuple(float(v) for v in self.origin)

    def world_to_cell(self, xy):
        if len(xy) != 2 or not all(math.isfinite(v) for v in xy):
            raise ValueError('Coordinates must be two finite numbers')
        dx, dy = xy[0] - self.origin[0], xy[1] - self.origin[1]
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        col = math.floor((c * dx + s * dy) / self.resolution)
        row = math.floor((-s * dx + c * dy) / self.resolution)
        if not (0 <= row < self.grid.shape[0] and 0 <= col < self.grid.shape[1]):
            raise ValueError(f'Point {tuple(xy)} is outside the map')
        return row, col

    def cell_to_world(self, cell):
        row, col = cell
        x, y = (col + 0.5) * self.resolution, (row + 0.5) * self.resolution
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        return (self.origin[0] + c * x - s * y, self.origin[1] + s * x + c * y)

    def classify(self):
        probability = self.grid.astype(np.float64) / 255.0
        if not self.negate:
            probability = 1.0 - probability
        occupied = probability > self.occupied_thresh
        free = probability < self.free_thresh
        return occupied, free, ~(occupied | free)


@dataclass
class MapLayers:
    forbidden: np.ndarray
    traversable: np.ndarray
    risk: np.ndarray
    clearance: np.ndarray
    components: np.ndarray
    region_count: int
    required_clearance: float = 0.0


class PlanningError(ValueError):
    """Planning rejection with structured diagnostics; compatible with ValueError."""

    def __init__(self, summary, reason, diagnostics, explanation):
        super().__init__(summary + "\n" + explanation)
        self.reason = reason
        self.diagnostics = diagnostics
        self.explanation = explanation


@dataclass
class PlannedPath:
    start: tuple
    goal: tuple
    cells: list
    points: list
    length: float
    cost: float
    expanded: int


def _reader():
    # Lazy import keeps pcd_to_pgm.py usable as both a script and a module.
    if __package__:
        from .pcd_to_pgm import read_pcd
    else:
        from pcd_to_pgm import read_pcd
    return read_pcd


def clean_points(points):
    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('Point cloud must be an Nx3 array')
    points = points[np.isfinite(points).all(axis=1)]
    if not len(points):
        raise ValueError('Point cloud has no finite points')
    return points.copy()


def project_points(points, config=None):
    """Keep legacy projection semantics; missing observations remain unknown.

    Any observed XY cell is free unless a point in the Z obstacle slice exists.
    This is NOT ray tracing or ground-surface verification.
    """
    config = config or ConversionConfig()
    config.validate()
    points = clean_points(points)
    lower = points[:, :2].min(axis=0)
    upper = points[:, :2].max(axis=0)
    if config.use_origin_center:
        lower = np.minimum(lower, 0)
        upper = np.maximum(upper, 0)
    lower -= config.padding
    upper += config.padding
    dimensions = []
    for span in upper - lower:
        size = float(span / config.resolution)
        if not math.isfinite(size) or size > config.max_cells:
            raise ValueError('Map is too large; crop the cloud or increase resolution')
        # Include the maximum point even when padding is zero and span is integral.
        dimensions.append(max(1, int(math.floor(size)) + 1) if config.padding == 0
                          else max(1, int(math.ceil(size))))
    width, height = dimensions
    if width * height > config.max_cells:
        raise ValueError(f'Map needs {width * height:,} cells; limit is {config.max_cells:,}')
    grid = np.full((height, width), 205, dtype=np.uint8)
    cells = np.floor((points[:, :2] - lower) / config.resolution).astype(np.int64)
    valid = (cells[:, 0] >= 0) & (cells[:, 0] < width) & (cells[:, 1] >= 0) & (cells[:, 1] < height)
    grid[cells[valid, 1], cells[valid, 0]] = 254
    sliced = valid & (points[:, 2] >= config.lidar_height - config.slice_below) & (
        points[:, 2] <= config.lidar_height + config.slice_above)
    # An empty obstacle slice is valid: keep observed cells free, not a process exit.
    grid[cells[sliced, 1], cells[sliced, 0]] = 0
    return OccupancyMap(grid, config.resolution, (*lower, 0.0),
                        config.occupied_thresh, config.free_thresh)


def analyze_map(occupancy, config=None):
    """Conservative circular-footprint clearance and risk cost, in meters.

    Unknown cells and exterior are obstacles. Subtract half a cell diagonal
    from center-to-center EDT so a footprint cannot intersect an obstacle cell.
    """
    from scipy.ndimage import distance_transform_edt, label
    config = config or AnalysisConfig()
    config.validate()
    _, free, _ = occupancy.classify()
    distances = distance_transform_edt(np.pad(free, 1, constant_values=False),
                                       sampling=occupancy.resolution)[1:-1, 1:-1]
    clearance = np.maximum(0.0, distances - occupancy.resolution / math.sqrt(2))
    traversable = free & (clearance > config.robot_radius + config.safety_margin)
    forbidden = ~traversable
    risk = np.zeros(free.shape, dtype=np.float32)
    if config.risk_distance > 0:
        remaining = clearance - config.robot_radius - config.safety_margin
        risk = np.clip(1.0 - remaining / config.risk_distance, 0.0, 1.0).astype(np.float32)
    risk[forbidden] = 1.0
    components, count = label(traversable)  # 4-connected == no-corner-cutting reachability
    return MapLayers(forbidden, traversable, risk, clearance.astype(np.float32),
                     components, int(count), config.robot_radius + config.safety_margin)


def _planning_failure(occupancy, layers, source, target, reason):
    """Explain a rejection without changing occupancy or relaxing safety constraints.

    Raw connectivity deliberately uses the same four-neighbor topology as the
    planner's no-corner-cutting rule. Only failed requests pay for this labeling.
    """
    from scipy.ndimage import label
    occupied, free, unknown = occupancy.classify()
    sizes = np.bincount(layers.components.ravel())
    endpoints = {}
    lines = [f'地图分辨率：{occupancy.resolution:g} m/格；要求净空 > '
             f'{layers.required_clearance:.3f} m（机器人半径 + 安全余量）。']
    for name, cell in (('start', source), ('goal', target)):
        region = int(layers.components[cell])
        state = ('occupied' if occupied[cell] else 'unknown' if unknown[cell]
                 else 'traversable' if layers.traversable[cell] else 'clearance')
        endpoints[name] = dict(cell=cell, state=state, region=region,
                               region_cells=int(sizes[region]) if region else 0,
                               clearance=float(layers.clearance[cell]))
        state_zh = dict(occupied='障碍', unknown='未知', traversable='可通行', clearance='净空不足')[state]
        name_zh = '起点' if name == 'start' else '终点'
        lines.append(f'{name_zh}：{state_zh}；净空 {layers.clearance[cell]:.3f} m；'
                     f'连通区 #{region}（{endpoints[name]["region_cells"]:,} 格）。')
    raw_connected = None
    if reason == 'disconnected':
        raw_regions, _ = label(free)
        raw_connected = bool(raw_regions[source] != 0 and raw_regions[source] == raw_regions[target])
        if raw_connected:
            lines.append('原因：未膨胀的空闲区原本连通，但机器人足迹与安全余量使通道断开。'
                         '请核验通道宽度、分辨率及散点；不要为了生成路径而缩小真实机器人尺寸。')
        else:
            lines.append('原因：未膨胀的已观测空闲区本身就不连通，障碍或未知栅格截断了通道。'
                         '仅减小机器人半径不能解决此类阻断。')
    else:
        lines.append('请重新在可通行区选点；白色空闲栅格也可能因靠近障碍、未知区或地图边界而净空不足。')
    lines.append('诊断图：绿=起点可达区，蓝=终点可达区，橙=空闲但净空不足，'
                 '黑=障碍，灰=未知。确认黑色散点确为噪声后，可用橡皮擦清除，再重新分析/规划。'
                 '橡皮擦不会清除未知区；缺少观测的通道须补充建图或经现场核验后手工编辑。')
    summary = ('No path: start and goal are in disconnected regions' if reason == 'disconnected'
               else ('Start' if reason == 'start_forbidden' else 'Goal') +
               ' is forbidden/unknown or lacks robot clearance')
    diagnostics = dict(endpoints=endpoints, raw_connected=raw_connected,
                       required_clearance=layers.required_clearance,
                       resolution=occupancy.resolution, region_count=layers.region_count)
    return PlanningError(summary, reason, diagnostics, '\n\n'.join(lines))


def plan_path(occupancy, layers, start, goal, risk_weight=4.0, max_expansions=2_000_000):
    """8-connected A* with admissible octile heuristic and no diagonal corner cuts."""
    if not math.isfinite(risk_weight) or risk_weight < 0 or max_expansions < 1:
        raise ValueError('Invalid planner parameters')
    if any(array.shape != occupancy.grid.shape for array in
           (layers.traversable, layers.risk, layers.components)):
        raise ValueError('Planning layers do not match map dimensions')
    if not np.isfinite(layers.risk).all() or np.any(layers.risk < 0):
        raise ValueError('Planning risk must be finite and nonnegative')
    source, target = occupancy.world_to_cell(start), occupancy.world_to_cell(goal)
    for name, cell in (('Start', source), ('Goal', target)):
        if not layers.traversable[cell]:
            raise _planning_failure(occupancy, layers, source, target, name.lower() + '_forbidden')
    if layers.components[source] != layers.components[target]:
        raise _planning_failure(occupancy, layers, source, target, 'disconnected')
    h, w = occupancy.grid.shape
    def heuristic(cell):
        dy, dx = abs(cell[0] - target[0]), abs(cell[1] - target[1])
        return (max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)) * occupancy.resolution
    frontier = [(heuristic(source), 0.0, source)]
    costs, parents, closed = {source: 0.0}, {}, set()
    moves = [(dr, dc) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
    while frontier:
        _, cost, cell = heapq.heappop(frontier)
        if cell in closed or cost > costs[cell]:
            continue
        closed.add(cell)
        if cell == target:
            cells = [cell]
            while cell != source:
                cell = parents[cell]
                cells.append(cell)
            cells.reverse()
            points = [occupancy.cell_to_world(c) for c in cells]
            length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
            return PlannedPath(tuple(start), tuple(goal), cells, points, length, cost, len(closed))
        if len(closed) >= max_expansions:
            raise ValueError('A* expansion limit reached; crop or downsample the map')
        row, col = cell
        for dr, dc in moves:
            nr, nc = row + dr, col + dc
            if not (0 <= nr < h and 0 <= nc < w) or not layers.traversable[nr, nc]:
                continue
            if dr and dc and (not layers.traversable[row + dr, col] or
                              not layers.traversable[row, col + dc]):
                continue
            neighbor = nr, nc
            if neighbor in closed:
                continue
            step = occupancy.resolution * (math.sqrt(2) if dr and dc else 1.0)
            step *= 1.0 + risk_weight * float((layers.risk[cell] + layers.risk[neighbor]) / 2)
            next_cost = cost + step
            if next_cost < costs.get(neighbor, math.inf):
                costs[neighbor], parents[neighbor] = next_cost, cell
                heapq.heappush(frontier, (next_cost + heuristic(neighbor), next_cost, neighbor))
    raise ValueError('No collision-free path exists')


def write_pcd(path, points):
    """Write edited XYZ coordinates, binary PCD; auxiliary source fields are not retained."""
    points = np.asarray(points, dtype='<f8')
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError('Expected finite Nx3 coordinates')
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('wb') as stream:
        stream.write(('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 8 8 8\n'
                      'TYPE F F F\nCOUNT 1 1 1\n'
                      f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                      f'POINTS {len(points)}\nDATA binary\n').encode('ascii'))
        stream.write(points.tobytes())


def write_pgm(path, grid):
    grid = np.asarray(grid, dtype=np.uint8)
    height, width = grid.shape
    with Path(path).open('wb') as stream:
        stream.write(f'P5\n{width} {height}\n255\n'.encode('ascii'))
        stream.write(np.flipud(grid).tobytes())


def export_map(occupancy, prefix):
    import yaml
    prefix = Path(prefix)
    prefix.parent.mkdir(parents=True, exist_ok=True)
    pgm, metadata = Path(str(prefix) + '.pgm'), Path(str(prefix) + '.yaml')
    write_pgm(pgm, occupancy.grid)
    metadata.write_text(yaml.safe_dump(dict(image=pgm.name, resolution=occupancy.resolution,
        origin=list(occupancy.origin), negate=occupancy.negate, occupied_thresh=occupancy.occupied_thresh,
        free_thresh=occupancy.free_thresh), sort_keys=False), encoding='utf-8')
    return pgm, metadata


def load_map(yaml_path):
    import yaml
    from PIL import Image
    yaml_path = Path(yaml_path)
    config = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
    if not isinstance(config, dict):
        raise ValueError('Map YAML must contain a mapping')
    image_path = yaml_path.parent / config['image']
    with Image.open(image_path) as image:
        if image.format != 'PPM' or image.mode != 'L':
            raise ValueError('Expected an 8-bit grayscale PGM map')
        grid = np.flipud(np.array(image, dtype=np.uint8))
    return OccupancyMap(grid, float(config['resolution']), tuple(config['origin']),
                        float(config.get('occupied_thresh', 0.65)),
                        float(config.get('free_thresh', 0.196)), int(config.get('negate', 0)))


@dataclass
class MapDocument:
    points: np.ndarray = field(default_factory=lambda: np.empty((0, 3), dtype=np.float64))
    source: str = ''
    conversion: ConversionConfig = field(default_factory=ConversionConfig)
    analysis: AnalysisConfig = field(default_factory=AnalysisConfig)
    occupancy: OccupancyMap = None
    layers: MapLayers = None
    path: PlannedPath = None
    edits: list = field(default_factory=list)
    _undo: list = field(default_factory=list, repr=False)

    def _snapshot(self):
        # Arrays are copy-on-edit; bounded history stores references, not full extra copies.
        self._undo.append((self.points, self.occupancy, list(self.edits)))
        self._undo = self._undo[-10:]

    def _invalidate(self, cloud=False):
        if cloud:
            self.occupancy = None
        self.layers = self.path = None

    def import_pcd(self, path):
        points = clean_points(_reader()(path))
        self.points, self.source = points, str(Path(path).resolve())
        self.edits, self._undo = [], []
        self._invalidate(cloud=True)
        return self

    def edit_rectangle(self, bounds, keep=False, z_range=None):
        if len(bounds) != 4 or not all(math.isfinite(v) for v in bounds):
            raise ValueError('Rectangle requires four finite bounds')
        x0, y0, x1, y1 = bounds
        if x0 > x1 or y0 > y1:
            raise ValueError('Rectangle bounds are reversed')
        selected = ((self.points[:, 0] >= x0) & (self.points[:, 0] <= x1) &
                    (self.points[:, 1] >= y0) & (self.points[:, 1] <= y1))
        if z_range is not None:
            if len(z_range) != 2 or not all(math.isfinite(v) for v in z_range) or z_range[0] > z_range[1]:
                raise ValueError('Invalid Z range')
            selected &= (self.points[:, 2] >= z_range[0]) & (self.points[:, 2] <= z_range[1])
        result = self.points[selected if keep else ~selected]
        if not len(result):
            raise ValueError('Edit would remove the entire point cloud')
        changed = len(self.points) - len(result)
        if changed:
            self._snapshot()
            self.points = result.copy()
            self.edits.append(dict(operation='crop' if keep else 'delete', bounds=list(bounds),
                                   z_range=z_range, removed=changed))
            self._invalidate(cloud=True)
        return changed

    def filter_z(self, z_min, z_max):
        if not len(self.points):
            raise ValueError('Import a point cloud first')
        lo, hi = self.points[:, :2].min(axis=0), self.points[:, :2].max(axis=0)
        return self.edit_rectangle((*lo, *hi), keep=True, z_range=(z_min, z_max))

    def transform(self, dx=0.0, dy=0.0, dz=0.0, yaw_degrees=0.0):
        if not len(self.points) or not all(math.isfinite(v) for v in (dx, dy, dz, yaw_degrees)):
            raise ValueError('Transform requires a point cloud and finite parameters')
        angle = math.radians(yaw_degrees)
        c, s = math.cos(angle), math.sin(angle)
        rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        self._snapshot()
        self.points = self.points @ rotation.T + [dx, dy, dz]
        self.edits.append(dict(operation='transform', dx=dx, dy=dy, dz=dz, yaw_degrees=yaw_degrees))
        self._invalidate(cloud=True)

    def undo(self):
        if not self._undo:
            return False
        self.points, self.occupancy, self.edits = self._undo.pop()
        self._invalidate()
        return True

    def convert(self, config=None):
        config = config or self.conversion
        occupancy = project_points(self.points, config)
        self.conversion, self.occupancy = config, occupancy
        self._invalidate()
        return occupancy

    def paint_rectangle(self, bounds, value):
        if self.occupancy is None:
            raise ValueError('Convert or load a map first')
        if value not in (0, 205, 254):
            raise ValueError('Paint value must be occupied=0, unknown=205 or free=254')
        if len(bounds) != 4 or not all(math.isfinite(v) for v in bounds):
            raise ValueError('Rectangle requires finite bounds')
        x0, y0, x1, y1 = bounds
        if x0 > x1 or y0 > y1:
            raise ValueError('Rectangle bounds are reversed')
        old = self.occupancy
        # Compute cell-center world coordinates in just the selected bounding box.
        c, s = math.cos(old.origin[2]), math.sin(old.origin[2])
        corners = np.array([[x0, y0], [x0, y1], [x1, y0], [x1, y1]]) - old.origin[:2]
        local = corners @ np.array([[c, -s], [s, c]]) / old.resolution
        low = np.maximum(0, np.floor(local.min(axis=0)).astype(int))
        high = np.minimum(old.grid.shape[::-1], np.ceil(local.max(axis=0)).astype(int) + 1)
        if np.any(high <= low):
            return 0
        cols, rows = np.meshgrid(np.arange(low[0], high[0]), np.arange(low[1], high[1]))
        lx, ly = (cols + .5) * old.resolution, (rows + .5) * old.resolution
        wx, wy = old.origin[0] + c * lx - s * ly, old.origin[1] + s * lx + c * ly
        mask = (wx >= x0) & (wx <= x1) & (wy >= y0) & (wy <= y1)
        # Canonical brush semantics work even on a loaded negate=1 map.
        stored_value = 255 - value if old.negate else value
        mask &= old.grid[rows, cols] != stored_value
        count = int(mask.sum())
        if count:
            self._snapshot()
            grid = old.grid.copy()
            grid[rows[mask], cols[mask]] = stored_value
            self.occupancy = OccupancyMap(grid, old.resolution, old.origin,
                                          old.occupied_thresh, old.free_thresh, old.negate)
            self.edits.append(dict(operation='paint', bounds=list(bounds), value=value, cells=count))
            self._invalidate()
        return count

    def paint_stroke(self, points, diameter_cells=5, value=0, occupied_only=False):
        """Paint a circular freehand stroke with ONE undo entry.

        Samples are world XY positions snapped to their map-cell centers. Each
        segment is rasterized as a capsule, so sparse mouse events leave no gaps.
        Diameter is in cells (1..200); erasing with occupied_only=True preserves
        unknown/unobserved cells and only turns classified obstacles into free.
        The point cloud is not changed. Rotated origins and negate are honored.
        """
        if self.occupancy is None:
            raise ValueError('Convert or load a map first')
        if (not isinstance(diameter_cells, (int, np.integer)) or isinstance(diameter_cells, bool)
                or not 1 <= diameter_cells <= 200):
            raise ValueError('Brush diameter must be an integer from 1 to 200 cells')
        if value not in (0, 205, 254) or (occupied_only and value != 254):
            raise ValueError('Invalid brush value; occupied-only eraser must paint free=254')
        points = np.asarray(points, dtype=np.float64)
        if points.ndim != 2 or points.shape[1] != 2 or not len(points) or len(points) > 100_000:
            raise ValueError('Stroke requires 1..100000 world XY samples')
        if not np.isfinite(points).all():
            raise ValueError('Stroke coordinates must be finite')
        old = self.occupancy
        # Validate all coordinates BEFORE editing, then deduplicate consecutive cells.
        cells = [old.world_to_cell(point) for point in points]
        anchors = []
        for row, col in cells:
            center = np.array([col + .5, row + .5])
            if not anchors or not np.array_equal(center, anchors[-1]):
                anchors.append(center)
        radius = diameter_cells / 2.0
        stored_value = 255 - value if old.negate else value
        grid = old.grid
        changed = 0
        segments = list(zip(anchors, anchors[1:])) or [(anchors[0], anchors[0])]
        for start, end in segments:
            # Subdivide long diagonals; a segment-local ROI keeps temporary memory
            # bounded instead of allocating a whole-map mask for every mouse event.
            pieces = max(1, int(np.ceil(np.max(np.abs(end - start)) / 64)))
            for index in range(pieces):
                a = start + (end - start) * (index / pieces)
                b = start + (end - start) * ((index + 1) / pieces)
                low = np.maximum(0, np.floor(np.minimum(a, b) - radius).astype(int))
                high = np.minimum(grid.shape[::-1],
                                  np.ceil(np.maximum(a, b) + radius).astype(int))
                cols, rows = np.meshgrid(np.arange(low[0], high[0]) + .5,
                                         np.arange(low[1], high[1]) + .5)
                dx, dy = b - a
                squared_length = dx * dx + dy * dy
                t = (np.clip(((cols - a[0]) * dx + (rows - a[1]) * dy) / squared_length, 0, 1)
                     if squared_length else 0)
                mask = ((cols - a[0] - t * dx) ** 2 +
                        (rows - a[1] - t * dy) ** 2 <= radius ** 2 + 1e-12)
                roi = grid[low[1]:high[1], low[0]:high[0]]
                mask &= roi != stored_value
                if occupied_only:
                    probability = roi.astype(np.float64) / 255.0
                    if not old.negate:
                        probability = 1.0 - probability
                    mask &= probability > old.occupied_thresh
                count = int(mask.sum())
                if not count:
                    continue
                if grid is old.grid:
                    grid = old.grid.copy()  # Copy once; never mutate an undo snapshot.
                    roi = grid[low[1]:high[1], low[0]:high[0]]
                roi[mask] = stored_value
                changed += count
        if changed:
            self._snapshot()
            self.occupancy = OccupancyMap(grid, old.resolution, old.origin,
                                          old.occupied_thresh, old.free_thresh, old.negate)
            self.edits.append(dict(operation='erase_stroke' if occupied_only else 'brush_stroke',
                points=points.tolist(), diameter_cells=int(diameter_cells), value=value,
                occupied_only=bool(occupied_only), cells=changed))
            self._invalidate()
        return changed

    def analyze(self, config=None):
        if self.occupancy is None:
            raise ValueError('Convert or load a map first')
        config = config or self.analysis
        layers = analyze_map(self.occupancy, config)
        self.analysis, self.layers, self.path = config, layers, None
        return layers

    def plan(self, start, goal):
        # Clear a previous successful path even if the new request fails.
        self.path = None
        if self.layers is None:
            self.analyze()
        self.path = plan_path(self.occupancy, self.layers, start, goal, self.analysis.risk_weight)
        return self.path

    def save_package(self, directory, overwrite=False):
        return save_package(self, directory, overwrite)

    @classmethod
    def load_package(cls, directory):
        return load_package(directory)


def save_package(document, directory, overwrite=False):
    """Save using a staging directory and rollback; never overwrite a source PCD.

    Only our own versioned packages may be replaced, and only on explicit request.
    The destination is a directory, not a ZIP or a ROS service endpoint.
    """
    if document.occupancy is None:
        document.convert()
    if document.layers is None:
        document.analyze()
    directory = Path(directory).expanduser().absolute()
    if directory.is_symlink():
        raise ValueError('Refusing to replace a symlink directory')
    if directory.exists():
        if not directory.is_dir():
            raise ValueError('Package destination must be a directory')
        if any(directory.iterdir()):
            if not overwrite:
                raise FileExistsError('Destination is not empty; explicitly enable overwrite')
            manifest = directory / 'package.json'
            try:
                existing = json.loads(manifest.read_text(encoding='utf-8'))
                valid = existing.get('format') == 'odin-map-package' and existing.get('version') == 1
            except (OSError, ValueError, AttributeError):
                valid = False
            if not valid:
                raise ValueError('Refusing to overwrite a directory that is not a map package')
        # Avoid deleting the input source if a user selects an enclosing package directory.
        if document.source and Path(document.source).resolve().is_relative_to(directory.resolve()):
            raise ValueError('Package destination contains the source PCD; choose another directory')
    directory.parent.mkdir(parents=True, exist_ok=True)
    stage = Path(tempfile.mkdtemp(prefix=f'.{directory.name}.tmp-', dir=directory.parent))
    backup = None
    try:
        export_map(document.occupancy, stage / 'map')
        if len(document.points):
            write_pcd(stage / 'edited.pcd', document.points)
        layers = document.layers
        np.savez_compressed(stage / 'layers.npz', forbidden=layers.forbidden,
            traversable=layers.traversable, risk=layers.risk, clearance=layers.clearance,
            components=layers.components)
        write_pgm(stage / 'forbidden.pgm', np.where(layers.forbidden, 0, 254))
        write_pgm(stage / 'traversable.pgm', np.where(layers.traversable, 254, 0))
        write_pgm(stage / 'risk.pgm', np.rint((1 - layers.risk) * 255))
        if document.path is not None:
            (stage / 'path.json').write_text(json.dumps(asdict(document.path), indent=2), encoding='utf-8')
        manifest = dict(format='odin-map-package', version=1,
            created_at=datetime.now(timezone.utc).isoformat(), source=document.source,
            map='map.yaml', cloud='edited.pcd' if len(document.points) else None,
            layers='layers.npz', path='path.json' if document.path is not None else None,
            array_origin='southwest', conversion=asdict(document.conversion),
            analysis=asdict(document.analysis), edits=document.edits,
            statistics=dict(points=len(document.points), regions=layers.region_count,
                traversable_cells=int(layers.traversable.sum()), forbidden_cells=int(layers.forbidden.sum())))
        (stage / 'package.json').write_text(json.dumps(manifest, indent=2, ensure_ascii=False), encoding='utf-8')
        if directory.exists():
            backup = directory.with_name(f'.{directory.name}.backup-{uuid.uuid4().hex}')
            directory.rename(backup)
        try:
            stage.rename(directory)
        except Exception:
            if backup is not None:
                backup.rename(directory)
                backup = None
            raise
        if backup is not None:
            shutil.rmtree(backup)
        return directory
    finally:
        if stage.exists():
            shutil.rmtree(stage)


def _package_member(directory, name):
    if not isinstance(name, str) or not name:
        raise ValueError('Invalid package member name')
    path = (directory / name).resolve()
    if not path.is_relative_to(directory.resolve()) or not path.is_file():
        raise ValueError(f'Missing or unsafe package member: {name}')
    return path


def load_package(directory):
    """Validate a package and recompute layers; never trust cached traversal data."""
    directory = Path(directory).expanduser().resolve()
    meta = json.loads((directory / 'package.json').read_text(encoding='utf-8'))
    if meta.get('format') != 'odin-map-package' or meta.get('version') != 1:
        raise ValueError('Unsupported map-package format/version')
    document = MapDocument(source=str(meta.get('source', '')),
        conversion=ConversionConfig(**meta['conversion']), analysis=AnalysisConfig(**meta['analysis']))
    document.conversion.validate()
    document.analysis.validate()
    map_yaml = _package_member(directory, meta['map'])
    import yaml
    map_config = yaml.safe_load(map_yaml.read_text(encoding='utf-8'))
    _package_member(directory, str(map_yaml.parent.relative_to(directory) / map_config['image']))
    document.occupancy = load_map(map_yaml)
    if meta.get('cloud'):
        document.points = clean_points(_reader()(_package_member(directory, meta['cloud'])))
    document.edits = list(meta.get('edits', []))
    document.analyze()
    if meta.get('path'):
        route = json.loads(_package_member(directory, meta['path']).read_text(encoding='utf-8'))
        # Replan the stored request to validate against the actual loaded map and footprint.
        document.plan(route['start'], route['goal'])
    return document
