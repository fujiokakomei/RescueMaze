"""python -m pytest tests -q"""
import math
import os

import numpy as np
import pytest

from rcj_maze.config import TILE, LidarConfig, SimConfig
from rcj_maze.gridsim import run_grid
from rcj_maze.lidar import Scan, SimLidar, TminiPlus, raycast
from rcj_maze.maze import PRESETS, Maze, generate, preset
from rcj_maze.perception import detect_walls, grid_correction, scan_to_map
from rcj_maze.planner import FornaxPlanner, LeftHandPlanner, RightHandNearestPlanner
from rcj_maze.simulation import Simulation


def full_scan(maze, pose, rng, cfg=None):
    """静止した姿勢 pose で1周分のスキャンを作る。"""
    cfg = cfg or LidarConfig()
    lid = SimLidar(maze.wall_boxes(), cfg, rng)
    t = 0.0
    while True:
        s = lid.step(pose, t, 0.02)
        t += 0.02
        if s is not None and t > 0.4:
            return s, lid.n


def map_points(scan, pose_map):
    return scan_to_map(scan, lambda ts: np.tile(pose_map, (len(ts), 1)), LidarConfig())


def test_presets_parse():
    for name in PRESETS:
        m = preset(name)
        assert m.hwalls.shape == (m.h + 1, m.w)
        assert len(m.reachable()) > 0


def test_save_load_roundtrip(tmp_path):
    m = generate(6, 5, seed=3)
    p = tmp_path / "m.json"
    m.save(p)
    m2 = Maze.load(p)
    assert (m2.hwalls == m.hwalls).all() and (m2.vwalls == m.vwalls).all() and m2.tiles == m.tiles


def test_raycast_closed_cell():
    m = Maze(1, 1)
    x, y = m.cell_center(0, 0)
    r, _ = raycast(x, y, np.radians([0, 90, 180, 270]), m.wall_boxes(), 12)
    assert np.allclose(r, TILE / 2 - 0.006, atol=1e-6)


@pytest.mark.parametrize("seed", range(40))
def test_detect_walls_random_cells(seed):
    rng = np.random.default_rng(seed)
    m = generate(5, 5, loops=0.3, black=0, seed=seed)
    cx, cy = int(rng.integers(5)), int(rng.integers(5))
    m.start = (cx, cy)
    # マス中心から少しずれた位置・向き
    off = rng.normal(0, 0.02, 2)
    dth = rng.normal(0, math.radians(3))
    x, y = m.cell_center(cx, cy)
    s, n = full_scan(m, (x + off[0], y + off[1], math.pi / 2 + dth), rng)
    pts, sens = map_points(s, np.array([off[0], off[1], math.pi / 2 + dth]))
    obs = detect_walls(pts, sens, (0, 0), n)
    for d in range(4):
        assert obs[d].state == ("wall" if m.has_wall(cx, cy, d) else "open"), (d, obs[d])


@pytest.mark.parametrize("seed", range(20))
def test_grid_correction_recovers_error(seed):
    rng = np.random.default_rng(100 + seed)
    m = generate(6, 6, loops=0.2, black=0, seed=seed)
    cx, cy = 2, 2
    m.start = (cx, cy)
    x, y = m.cell_center(cx, cy)
    s, _ = full_scan(m, (x, y, math.pi / 2), rng)
    # 推定姿勢をわざとずらす
    ex, ey, eth = rng.uniform(-0.05, 0.05), rng.uniform(-0.05, 0.05), math.radians(rng.uniform(-6, 6))
    pts, _ = map_points(s, np.array([ex, ey, math.pi / 2 + eth]))
    c = grid_correction(pts, (ex, ey))
    assert c.ok
    assert abs(eth + c.dtheta) < math.radians(0.8)
    # 向きを直した後の位置(推定位置まわりに回してから平行移動)
    if c.dx is not None:
        assert abs(ex + c.dx) < 0.012
    if c.dy is not None:
        assert abs(ey + c.dy) < 0.012


@pytest.mark.parametrize("name", list(PRESETS))
@pytest.mark.parametrize("P", [FornaxPlanner, LeftHandPlanner, RightHandNearestPlanner])
def test_planners_finish_presets(name, P):
    r = run_grid(preset(name), P())
    assert r.finished and r.returned and r.coverage == 1


def test_fornax_random_mazes():
    for seed in range(30):
        r = run_grid(generate(9, 7, loops=0.15, black=0.05, seed=seed), FornaxPlanner())
        assert r.finished and r.returned and r.coverage == 1, seed


def test_physics_sim_small_maze():
    s = Simulation(preset("例: 行き止まりの枝"), FornaxPlanner(), SimConfig(seed=4)).run()
    assert s.returned and s.coverage == 1 and s.collisions == 0 and s.wall_errors == 0


REAL = os.path.join(os.path.dirname(__file__), "data", "tmini_plus_6s.bin")


@pytest.mark.skipif(not os.path.exists(REAL), reason="実機データなし")
def test_real_packets_parse():
    scans = []
    d = TminiPlus(None, on_scan=scans.append)
    raw = open(REAL, "rb").read()
    for i in range(0, len(raw), 997):
        d.feed(raw[i:i + 997], i / 12000)
    assert d.stats["bad"] == 0 and len(scans) >= 30
    s = scans[5]
    deg = np.degrees(np.unwrap(s.angles))
    assert 600 < len(s.ranges) < 720
    assert 355 < abs(deg[0] - deg[-1]) < 361
    assert (np.diff(deg) < 0).all()      # 時計回り → 地図座標では角度が減っていく
