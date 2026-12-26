"""物理シミュレーション: 迷路の中で差動二輪ロボット・仮想 LiDAR・床センサーを動かし、Explorer を走らせる。"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .config import TILE, SimConfig
from .controller import Explorer
from .frames import Frame
from .lidar import SimLidar
from .maze import Maze, dir_to_theta
from .perception import wrap


class SimRobot:
    def __init__(self, maze: Maze, cfg: SimConfig, rng: np.random.Generator, place_noise=(0.01, 0.03)):
        self.maze = maze
        self.cfg = cfg.robot
        self.rng = rng
        self.boxes = maze.wall_boxes()
        sx, sy = maze.cell_center(*maze.start)
        self.pose = np.array([sx + rng.normal(0, place_noise[0]), sy + rng.normal(0, place_noise[0]),
                              dir_to_theta(maze.start_dir) + rng.normal(0, place_noise[1])])
        self.v = 0.0
        self.w = 0.0
        self.odo = np.zeros(3)
        self.scale = 1 + rng.normal(0, self.cfg.odo_scale_sigma)
        self.bias = rng.normal(0, self.cfg.gyro_drift)
        self.collisions = 0
        self.dist = 0.0

    def step(self, dt, v_cmd, w_cmd):
        c = self.cfg
        dv = np.clip(v_cmd - self.v, -c.accel * dt, c.accel * dt)
        vmax = c.v_max * (0.4 if self.in_swamp() else 1.0)    # 沼では遅くなる
        self.v = float(np.clip(self.v + dv, -vmax, vmax))
        self.w = float(np.clip(w_cmd, -c.w_max, c.w_max))
        slip = 1 + self.rng.normal(0, c.slip_noise)
        ds = self.v * dt * slip
        dth = self.w * dt * (1 + self.rng.normal(0, c.slip_noise))
        x, y, th = self.pose
        nx = x + ds * math.cos(th + dth / 2)
        ny = y + ds * math.sin(th + dth / 2)
        if self._hits(nx, ny):
            self.collisions += 1
            nx, ny = x, y
            ds = 0.0
            self.v = 0.0
        self.pose = np.array([nx, ny, wrap(th + dth)])
        self.dist += abs(ds)
        # オドメトリ: 距離はエンコーダー(倍率誤差+ノイズ)、向きはジャイロ(バイアス)
        ods = ds * self.scale + self.rng.normal(0, c.odo_noise * math.sqrt(abs(ds) + 1e-12))
        odth = dth + self.bias * dt
        ox, oy, oth = self.odo
        self.odo = np.array([ox + ods * math.cos(oth + odth / 2), oy + ods * math.sin(oth + odth / 2), oth + odth])

    def _hits(self, x, y):
        b = self.boxes
        cx = np.clip(x, b[:, 0], b[:, 2])
        cy = np.clip(y, b[:, 1], b[:, 3])
        return bool(np.any((cx - x) ** 2 + (cy - y) ** 2 < self.cfg.radius ** 2))

    def in_swamp(self):
        i, j = int(self.pose[0] // TILE), int(self.pose[1] // TILE)
        return self.maze.inside(i, j) and self.maze.tile(i, j) == "swamp"

    def floor_black(self):
        """床センサー(ロボット前寄りの1点)が黒タイルの上か。"""
        x, y, th = self.pose
        px, py = x + 0.06 * math.cos(th), y + 0.06 * math.sin(th)
        i, j = int(px // TILE), int(py // TILE)
        if not self.maze.inside(i, j):
            return False
        # タイルの縁 2cm は判定しない(境界のまたぎ)
        fx, fy = px / TILE - i, py / TILE - j
        inner = 0.07 < fx < 0.93 and 0.07 < fy < 0.93
        return inner and self.maze.tile(i, j) == "black"


@dataclass
class SimStats:
    t: float = 0.0
    moves: int = 0
    collisions: int = 0
    wall_errors: int = 0
    walls_checked: int = 0
    pose_err: float = 0.0
    max_pose_err: float = 0.0
    heading_err: float = 0.0
    done: bool = False
    returned: bool = False
    coverage: float = 0.0
    errors: list = field(default_factory=list)


class Simulation:
    def __init__(self, maze: Maze, planner, cfg: SimConfig | None = None, time_limit=480.0):
        self.cfg = cfg or SimConfig()
        self.maze = maze
        self.rng = np.random.default_rng(self.cfg.seed)
        self.robot = SimRobot(maze, self.cfg, self.rng)
        self.lidar = SimLidar(maze.wall_boxes(), self.cfg.lidar, self.rng)
        self.ex = Explorer(planner, self.cfg.lidar, self.cfg.control, self.lidar.n)
        self.frame = Frame(maze)
        self.t = 0.0
        self.time_limit = time_limit
        self.stats = SimStats()
        self.last_scan = None
        self.trail = []
        self._checked = 0
        self.ex.on_odometry(0.0, self.robot.odo)

    def step(self):
        """dt だけ進める。終わったら False。"""
        if self.stats.done:
            return False
        dt = self.cfg.dt
        v, w = self.ex.command()
        self.robot.step(dt, v, w)
        self.t += dt
        self.ex.on_odometry(self.t, self.robot.odo)
        scan = self.lidar.step(self.robot.pose, self.t - dt, dt)
        if scan is not None:
            self.last_scan = scan
            self.ex.on_scan(scan)
        self.ex.on_floor(self.robot.floor_black())
        if len(self.trail) == 0 or np.hypot(*(self.robot.pose[:2] - self.trail[-1])) > 0.01:
            self.trail.append(self.robot.pose[:2].copy())
        self._update_stats()
        if self.ex.state == "DONE" or self.t >= self.time_limit:
            self._finish()
            return False
        return True

    def true_est_pose(self):
        return self.frame.pose_to_true(self.ex.loc.pose)

    def _update_stats(self):
        s = self.stats
        s.t = self.t
        s.collisions = self.robot.collisions
        est = self.true_est_pose()
        e = math.hypot(est[0] - self.robot.pose[0], est[1] - self.robot.pose[1])
        s.pose_err = e
        s.max_pose_err = max(s.max_pose_err, e)
        s.heading_err = abs(wrap(est[2] - self.robot.pose[2]))
        log = self.ex.wall_log
        while self._checked < len(log):
            cell, dec = log[self._checked]
            self._checked += 1
            s.moves += 1
            tc = self.frame.cell_to_true(cell)
            if not self.maze.inside(*tc):
                # 自己位置を見失って迷路の外のタイルにいると思っている: 全部まちがい
                s.walls_checked += len(dec)
                s.wall_errors += len(dec)
                s.errors.append((round(self.t, 1), tc, "迷路の外", None, None))
                continue
            for d, v in dec.items():
                truth = self.maze.has_wall(*tc, self.frame.dir_to_true(d))
                s.walls_checked += 1
                if v is None or v != truth:
                    s.wall_errors += 1
                    s.errors.append((round(self.t, 1), tc, "NESW"[self.frame.dir_to_true(d)], v, truth))

    def _finish(self):
        s = self.stats
        s.done = True
        s.returned = self.ex.state == "DONE" and self.ex.cur == (0, 0)
        reach = self.maze.reachable()
        seen = {self.frame.cell_to_true(c) for c in self.ex.k.visited}
        s.coverage = len(seen & reach) / len(reach)

    def run(self, max_time=None):
        if max_time:
            self.time_limit = max_time
        while self.step():
            pass
        return self.stats
