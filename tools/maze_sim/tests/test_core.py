"""python -m pytest tests -q"""
import math
import os

import numpy as np
import pytest

from rcj_maze.config import FLOOR_H, TILE, ControlConfig, LidarConfig, SimConfig
from rcj_maze.gridsim import run_grid
from rcj_maze.lidar import Scan, SimLidar, TminiPlus, raycast
from rcj_maze.maze import PRESETS, Floor, Maze, Obstacle, Slope, generate, preset
from rcj_maze.perception import detect_walls, find_passage, grid_correction, scan_to_map
from rcj_maze.planner import FornaxPlanner, Knowledge, LeftHandPlanner, RightHandNearestPlanner
from rcj_maze.scene import Scene, Solids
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


# ---------------------------------------------------------------- 障害物と複数階
def corridor(floors=1, w=6, slopes=()):
    """東西にまっすぐな通路(各階 w x 1)。スタートは西の端で東向き。"""
    return Maze(w, 1, floors=[Floor(w, 1) for _ in range(floors)], slopes=slopes, start=(0, 0, 0), start_dir=1)


def put(m, x, y, w, h=None, f=0, rnd=False):
    """マス単位の位置 (x, y) に障害物を置く。"""
    m.floors[f].obstacles.append(Obstacle(x * TILE, y * TILE, w, h or w, rnd))
    return m


def run_sim(m, seed=0, planner=FornaxPlanner):
    sim = Simulation(m, planner(), SimConfig(seed=seed), time_limit=600)
    return sim, sim.run()


def perfect(s):
    return s.returned and s.coverage == 1 and s.collisions == 0 and s.wall_errors == 0 and s.floor_errors == 0


def test_save_load_floors_and_obstacles(tmp_path):
    m = generate(6, 5, seed=2, floors=3, obstacles=0.1)
    assert len(m.slopes) >= 2 and any(fl.obstacles for fl in m.floors)
    m.save(tmp_path / "m.json")
    assert Maze.load(tmp_path / "m.json").to_dict() == m.to_dict()


def test_load_old_single_floor_json():
    """階が無かった頃の保存ファイルも読める。"""
    m = generate(4, 3, seed=1)
    fl = m.floors[0].to_dict()
    old = dict(w=4, h=3, name="old", hwalls=fl["hwalls"], vwalls=fl["vwalls"], tiles=fl["tiles"],
               start=[1, 0], start_dir=0)
    m2 = Maze.from_dict(old)
    assert (m2.hwalls == m.hwalls).all() and m2.start == (1, 0, 0) and m2.floors[0].obstacles == []


def test_slope_connects_only_its_ends():
    s = Slope(2, 0, 0, 1, 2)
    m = corridor(2, slopes=[s])
    assert m.move((1, 0, 0), 1) == ((4, 0, 1), s) and m.move((4, 0, 1), 3) == ((1, 0, 0), s)
    assert m.reachable() == {(0, 0, 0), (1, 0, 0), (4, 0, 1), (5, 0, 1)}
    m.set_wall(1, 0, 1, True)            # 坂の入口は壁でふさげない
    assert not m.has_wall(1, 0, 1)
    for bad in (Slope(0, 0, 0, 1, 2), Slope(2, 0, 1, 1, 2), Slope(3, 0, 0, 1, 1), Slope(1, 0, 0, 1, 4)):
        with pytest.raises(ValueError):
            m.add_slope(bad)
    m.remove_slope(s)
    assert m.slope_at(2, 0, 0) is None and m.tile(2, 0) == "normal"


def test_passage_truth():
    assert corridor().passage((0, 0, 0), 1) == 0
    assert corridor(1).passage((0, 0, 0), 1) == 0
    side = put(corridor(), 1.5, 0.15, 0.06)              # 南の壁ぎわ → 東へ進むなら左(北)へよける
    assert -0.048 <= side.passage((0, 0, 0), 1) < 0
    assert side.passage((2, 0, 0), 3) == -side.passage((0, 0, 0), 1)
    assert put(corridor(), 1.5, 0.5, 0.10).passage((0, 0, 0), 1) is None


@pytest.mark.parametrize("rnd", [False, True])
@pytest.mark.parametrize("x, y, size, expect", [(1.5, 0.14, 0.065, "left"), (1.4, 0.86, 0.065, "right"),
                                                (1.5, 0.5, 0.10, "blocked"), (3.5, 0.5, 0.12, "clear")])
def test_find_passage_from_scan(x, y, size, expect, rnd):
    m = put(corridor(), x, y, size, rnd=rnd)
    rng = np.random.default_rng(0)
    lid = SimLidar(None, LidarConfig(), rng)
    lid.scene = Scene(m, [Solids(m, 0)], 0)
    cx, cy = m.cell_center(0, 0)
    scan, t = None, 0.0
    while scan is None or t < 0.4:
        scan, t = lid.step((cx, cy, 0.0), t, 0.02) or scan, t + 0.02
    pts, _ = map_points(scan, np.array([0, 0, 0.0]))     # 地図の原点 = スタートのマス、東向き
    p = find_passage(pts, np.zeros(3), (0, 0), 1, ControlConfig())
    if expect == "blocked":
        assert p is None
    else:
        assert {"left": p.shift < 0, "right": p.shift > 0, "clear": p.shift == 0}[expect]


@pytest.mark.parametrize("tiles", [1, 2, 3])
def test_lidar_sees_ramp_surface_and_floor(tiles):
    """平らな所からは坂の面に、坂の上からは手前の床に、LiDAR の高さから決まる距離で当たる。"""
    m = corridor(2, w=8, slopes=[Slope(3, 0, 0, 1, tiles)])
    solids = [Solids(m, f) for f in range(2)]
    s, h = m.slopes[0], LidarConfig().mount_z
    foot, run = 3 * TILE, h / (FLOOR_H / s.length)       # 坂の面が LiDAR の高さになるのは、下の端から run 先
    x, y = m.cell_center(2, 0)
    r, _ = Scene(m, solids, 0).cast(x, y, h, np.array([0.0]), None, 12)
    assert r[0] == pytest.approx(foot + run - x)
    lid = SimLidar(None, LidarConfig(), np.random.default_rng(0))
    lid.scene = Scene(m, solids, 0, s)
    px = foot + s.length / 2
    pitch = math.atan2(FLOOR_H, s.length)
    r, _ = lid._cast(px, y, np.array([math.pi, 0.0]), 0.0, FLOOR_H / 2, pitch)
    if foot - run > 0.006:
        assert r[0] * math.cos(pitch) == pytest.approx(px - (foot - run))
    assert r[1] == np.inf                                 # 上り側は上の階の壁を越えていく


@pytest.mark.parametrize("kind", ["ramp", "stairs"])
@pytest.mark.parametrize("tiles", [1, 2, 3])
def test_physics_slope_up_and_down(tiles, kind):
    m = corridor(2, w=7, slopes=[Slope(2, 0, 0, 1, tiles, kind)])
    sim, s = run_sim(m, seed=tiles)
    known = sim.ex.k.slopes[((0, 1, 0), 0)]               # スタートの向き(東)が地図の北
    assert known.tiles == tiles and known.kind == kind and known.to == (0, 2 + tiles, 1)
    assert perfect(s), (s, sim.ex.events)


def test_physics_start_on_upper_floor():
    m = corridor(2, w=7, slopes=[Slope(2, 0, 0, 1, 2)])
    m.start, m.start_dir = (6, 0, 1), 3
    sim, s = run_sim(m)
    assert perfect(s) and {c[2] for c in sim.ex.k.visited} == {0, -1}


def test_physics_avoids_and_gives_up_on_obstacles():
    m = put(put(corridor(), 1.5, 0.15, 0.06), 4.5, 0.5, 0.11, rnd=True)
    sim, s = run_sim(m)
    assert perfect(s) and sim.ex.shifts >= 2 and sim.ex.k.blocked == {(0, 4, 0)}


@pytest.mark.parametrize("seed", range(4))
def test_physics_random_floors_and_obstacles(seed):
    _, s = run_sim(generate(5, 4, loops=0.12, black=0.04, seed=seed, floors=2, obstacles=0.08), seed)
    assert perfect(s)


@pytest.mark.parametrize("P", [FornaxPlanner, LeftHandPlanner, RightHandNearestPlanner])
def test_planners_random_floors_and_obstacles(P):
    for seed in range(20):
        r = run_grid(generate(7, 6, black=0.04, seed=seed, floors=1 + seed % 3, obstacles=0.06), P(), max_moves=6000)
        assert r.finished and r.returned and r.coverage == 1, seed


def test_generated_obstacles_are_clear_cut():
    """自動生成の障害物は、そのマスへの入り方によって通れたり通れなかったりしない。"""
    for seed in range(10):
        m = generate(7, 6, seed=seed, floors=2, obstacles=0.1)
        for f, fl in enumerate(m.floors):
            for o in list(fl.obstacles):
                fl.obstacles = [o]           # 隣のマスの障害物は数えない
                x, y = int(o.x // TILE), int(o.y // TILE)
                sides = [m.passage((x, y, f), d) is None for d in range(4) if not m.has_wall(x, y, d, f)]
                assert len(set(sides)) == 1


def test_blocking_a_visited_cell_keeps_the_way_home():
    """行ったことのあるマスへ別の向きから入れなくても、そのマス自体は通れるままにする。"""
    k = Knowledge()
    for c in ((0, 0, 0), (0, 1, 0)):
        k.visit(c)
    k.set_wall((0, 0, 0), 0, False)
    k.mark_blocked((0, 0, 0), 0)
    assert (0, 1, 0) not in k.blocked and k.open_neighbors((0, 0, 0)) == []
    k.set_wall((0, 1, 0), 1, False)
    k.mark_blocked((0, 1, 0), 1)
    assert (1, 1, 0) in k.blocked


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
