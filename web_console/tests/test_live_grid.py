import math
from types import SimpleNamespace

import numpy as np
import pytest

from web_console import core
from web_console.live_grid import (
    LiveGrid,
    filter_points,
    transform_points,
    transform_to_matrix,
    validate_map_name,
)


def transform(tx=0.0, ty=0.0, tz=0.0, qx=0.0, qy=0.0, qz=0.0, qw=1.0):
    return SimpleNamespace(
        translation=SimpleNamespace(x=tx, y=ty, z=tz),
        rotation=SimpleNamespace(x=qx, y=qy, z=qz, w=qw),
    )


def cell_at(grid, x, y):
    snapshot = grid.occupancy_snapshot()
    assert snapshot is not None
    _, width, height, resolution, origin_x, origin_y, cells = snapshot
    column = math.floor((x - origin_x) / resolution)
    row = math.floor((y - origin_y) / resolution)
    assert 0 <= column < width and 0 <= row < height
    return int(cells[row, column])


def test_filter_points_applies_height_range_and_radius():
    points = np.array([
        [1.0, 0.0, 0.0],
        [1.0, 0.0, 0.35],
        [1.0, 0.0, -0.45],
        [0.01, 0.0, 0.0],
        [40.0, 0.0, 0.0],
        [math.nan, 0.0, 0.0],
    ], dtype=np.float32)
    kept = filter_points(points, -0.4, 0.3, min_range=0.1, max_range=20.0)
    assert kept.tolist() == [[1.0, 0.0, 0.0]]


def test_transform_to_matrix_and_transform_points_apply_rigid_transform():
    half = math.sqrt(0.5)
    matrix = transform_to_matrix(transform(10.0, 20.0, 30.0, qz=half, qw=half))
    points = np.array([[1.0, 0.0, 0.0], [0.0, 2.0, 0.0]], dtype=np.float32)
    transformed = transform_points(points, matrix)
    np.testing.assert_allclose(
        transformed, [[10.0, 21.0, 30.0], [8.0, 20.0, 30.0]], atol=1e-6)


@pytest.mark.parametrize("q", [
    (0.0, 0.0, 0.0, 0.0),
    (math.nan, 0.0, 0.0, 1.0),
])
def test_transform_rejects_invalid_quaternion(q):
    with pytest.raises(ValueError, match="四元数"):
        transform_to_matrix(transform(qx=q[0], qy=q[1], qz=q[2], qw=q[3]))


def test_update_marks_hit_occupied_and_clears_only_the_ray():
    grid = LiveGrid(resolution=1.0, initial_size_m=10.0)
    grid.set_available(True)
    grid.set_enabled(True)

    result = grid.update(np.array([[3.0, 0.0, 0.0]]), (0.0, 0.0, 0.0))
    # A single free-space observation is below the occupancy threshold.
    assert cell_at(grid, 1.0, 0.0) == -1
    result = grid.update(np.array([[3.0, 0.0, 0.0]]), (0.0, 0.0, 0.0))
    assert result["points_used"] == 1
    assert cell_at(grid, 1.0, 0.0) == 0
    assert cell_at(grid, 2.0, 0.0) == 0
    assert cell_at(grid, 3.0, 0.0) == 100
    assert cell_at(grid, 4.0, 0.0) == -1


def test_empty_update_and_invalid_origin_do_not_increment_generation():
    grid = LiveGrid(resolution=0.1)
    grid.set_available(True)
    grid.set_enabled(True)
    empty = grid.update(np.empty((0, 3), dtype=np.float32), (0.0, 0.0, 0.0))
    assert empty["points_used"] == 0
    invalid = grid.update(np.array([[1.0, 0.0, 0.0]]), (math.nan, 0.0, 0.0))
    assert invalid["points_used"] == 0
    assert "原点" in invalid["error"]
    assert grid.status()["updates"] == 0
    assert grid.occupancy_snapshot() is None


def test_grid_expands_and_preserves_existing_cells():
    grid = LiveGrid(resolution=1.0, initial_size_m=10.0)
    grid.set_available(True)
    grid.set_enabled(True)
    grid.update(np.array([[1.0, 0.0, 0.0]]), (0.0, 0.0, 0.0))
    first = grid.occupancy_snapshot()
    assert first is not None

    grid.update(np.array([[20.0, 20.0, 0.0]]), (0.0, 0.0, 0.0))
    expanded = grid.occupancy_snapshot()
    assert expanded is not None
    assert expanded[1] > first[1]
    assert cell_at(grid, 1.0, 0.0) == 100
    assert cell_at(grid, 20.0, 20.0) == 100


def test_grid_rejects_expansion_above_max_cells():
    grid = LiveGrid(resolution=0.01, initial_size_m=0.5, max_cells=10_000)
    grid.set_available(True)
    grid.set_enabled(True)
    result = grid.update(np.array([[5.0, 0.0, 0.0]]), (0.0, 0.0, 0.0))
    assert result["points_used"] == 0
    assert "上限" in result["error"]
    assert grid.occupancy_snapshot() is None


def test_png_pgm_yaml_are_consistent_and_origin_row_is_bottom(tmp_path):
    grid = LiveGrid(resolution=1.0, initial_size_m=10.0)
    grid.set_available(True)
    grid.set_enabled(True)
    for _ in range(3):
        grid.update(np.array([[2.0, 2.0, 0.0]]), (0.0, 0.0, 0.0))

    snapshot = grid.occupancy_snapshot()
    assert snapshot is not None
    _, width, height, resolution, origin_x, origin_y, cells = snapshot
    packet = grid.map_packet()
    assert packet["png"].startswith(b"\x89PNG\r\n\x1a\n")
    assert (packet["width"], packet["height"]) == (width, height)
    assert packet["origin"] == {"x": origin_x, "y": origin_y}

    saved = grid.save(str(tmp_path), "site_map")
    pgm = open(saved["pgm"], "rb").read()
    header = "P5\n{} {}\n255\n".format(width, height).encode("ascii")
    assert pgm.startswith(header)
    pixels = pgm[len(header):]
    assert len(pixels) == width * height
    # ROS row 0 is bottom; PGM row 0 is top.
    column = math.floor((2.0 - origin_x) / resolution)
    row = math.floor((2.0 - origin_y) / resolution)
    assert cells[row, column] == 100
    assert pixels[(height - 1 - row) * width + column] == 0
    assert pixels.count(b"\xfe") > 0
    assert pixels.count(b"\xcd") == width * height - pixels.count(b"\xfe") - pixels.count(b"\x00")

    yaml_text = open(saved["yaml"], encoding="ascii").read()
    assert "image: site_map.pgm" in yaml_text
    assert "resolution: 1.000000" in yaml_text
    assert "origin: [{:.6f}, {:.6f}, 0.0]".format(origin_x, origin_y) in yaml_text
    loaded = core.load_pgm_yaml(saved["yaml"])
    assert loaded is not None
    assert loaded[:3] == (width, height, pytest.approx(1.0))


@pytest.mark.parametrize("name", ["../escape", "a/b", ".hidden", "", "x" * 65])
def test_save_rejects_unsafe_map_names(tmp_path, name):
    grid = LiveGrid()
    with pytest.raises(ValueError):
        grid.save(str(tmp_path), name)
    assert list(tmp_path.iterdir()) == []


def test_validate_map_name_accepts_expected_names():
    assert validate_map_name("d1_site-new_2") == "d1_site-new_2"


def test_sparse_storage_only_allocates_observed_tiles():
    grid = LiveGrid(resolution=1.0)
    grid.set_enabled(True)
    # Observations share world coordinates but are 2500 cells apart on each
    # axis. An enclosing dense grid would exceed the old four-million limit.
    for x, y in [(-600, -600), (1900, 1900)]:
        result = grid.update([[x + 2, y, 0]], (x, y, 0))
        assert result["points_used"] == 1
    status = grid.status()
    assert status["width"] * status["height"] > grid.max_cells
    assert status["tiles"] == 2
    assert status["allocated_cells"] == 2 * 256**2
    assert status["preview_cropped"]
    _, width, height, _, ox, oy, cells = grid.occupancy_snapshot(preview=True)
    assert (width, height) == (1024, 1024)
    assert cells[int(1900 - oy), int(1902 - ox)] == 100


def test_cross_tile_rays_deduplicate_per_frame():
    grid = LiveGrid(resolution=1.0)
    grid.set_enabled(True)
    # Both rays clear the same cells, across the negative-to-positive boundary.
    points = [[1, 0, 0], [2, 0, 0], [2, 0, 0]]
    result = grid.update(points, (-2, 0, 0))
    assert result["free_cells"] == 4
    assert result["occupied_cells"] == 2
    assert grid.status()["tiles"] == 2
    assert cell_at(grid, -1, 0) == -1
    assert cell_at(grid, 0, 0) == -1
    assert cell_at(grid, 2, 0) == 100
    grid.update(points, (-2, 0, 0))
    assert cell_at(grid, -1, 0) == 0
    assert cell_at(grid, 0, 0) == 0


def test_tile_budget_rejects_entire_frame_without_dropping_existing_tiles():
    grid = LiveGrid(resolution=1.0, max_cells=256**2)
    grid.set_enabled(True)
    grid.update([[101, 100, 0]], (100, 100, 0))
    before = grid.occupancy_snapshot()
    result = grid.update([[100, 100, 0], [260, 100, 0]], (100, 100, 0))
    assert "上限" in result["error"]
    after = grid.occupancy_snapshot()
    assert after[:-1] == before[:-1]
    np.testing.assert_array_equal(after[-1], before[-1])
    assert grid.status()["tiles"] == 1
    grid.clear()
    assert grid.status()["allocated_cells"] == 0


def test_save_streams_full_map_not_the_preview(tmp_path, monkeypatch):
    from web_console import live_grid

    grid = LiveGrid(resolution=1.0)
    grid.set_enabled(True)
    for x, y in [(-300, -300), (900, 200)]:
        grid.update([[x + 2, y, 0]], (x, y, 0))
    assert grid.map_packet()["preview_cropped"]
    width = grid.status()["width"]
    render = grid._render
    stripes = []

    def bounded_render(bounds, pgm=False):
        x0, y0, x1, y1 = bounds
        assert pgm and x1 - x0 == width and y1 - y0 <= 32
        stripes.append(bounds)
        return render(bounds, pgm=pgm)

    monkeypatch.setattr(live_grid, "EXPORT_STRIPE_BYTES", width * 32)
    monkeypatch.setattr(grid, "_render", bounded_render)
    saved = grid.save(tmp_path, "tiles")
    assert len(stripes) > 1
    with open(saved["pgm"], "rb") as fh:
        assert fh.readline() == b"P5\n"
        assert list(map(int, fh.readline().split())) == [width, saved["height"]]
        assert fh.readline() == b"255\n"
        pixels = np.frombuffer(fh.read(), dtype=np.uint8).reshape(saved["height"], width)[::-1]
    ox, oy = saved["origin"].values()
    assert pixels[int(-300 - oy), int(-298 - ox)] == 0
    assert pixels[int(200 - oy), int(902 - ox)] == 0
    assert pixels[int(-oy), int(-ox)] == 205


def test_long_ray_has_no_gap_at_sampling_batch_boundary():
    grid = LiveGrid(resolution=1.0)
    grid.set_enabled(True)
    for _ in range(2):
        result = grid.update([[700, 0, 0]], (0, 0, 0))
        assert result["free_cells"] == 700
    assert cell_at(grid, 511, 0) == 0
    assert cell_at(grid, 512, 0) == 0
    assert cell_at(grid, 699, 0) == 0
    assert cell_at(grid, 700, 0) == 100
