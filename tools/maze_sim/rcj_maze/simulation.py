"""物理シミュレーション: 迷路の中で差動二輪ロボット・仮想 LiDAR・床センサー・IMU を動かし、Explorer を走らせる。

ロボットの位置は (x, y) と階 f。坂の上では前後の車軸の高さから傾きを求め、坂の真ん中を越えたら次の階にいるとする。
"""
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
from .scene import Scene, Solids, ground_height


class SimRobot:
    def __init__(self, maze: Maze, cfg: SimConfig, rng: np.random.Generator, place_noise=(0.01, 0.03)):
        self.maze = maze
        self.cfg = cfg.robot
        self.rng = rng
        self.solids = [Solids(maze, f) for f in range(len(maze.floors))]
        self.f = maze.start[2]
        self.slope = None        # 前後どちらかの車輪が乗っている坂
        self.z = ground_height(maze, None, self.f, 0, 0)
        self.pitch = 0.0         # 前上がりが +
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
        # 坂の乱数は別にする(坂の無い迷路の結果を変えないため)
        self.rng_slope = np.random.default_rng([cfg.seed, 1])
        self.pitch_bias = self.rng_slope.normal(0, self.cfg.pitch_bias)

    def step(self, dt, v_cmd, w_cmd):
        c = self.cfg
        dv = np.clip(v_cmd - self.v, -c.accel * dt, c.accel * dt)
        vmax = c.v_max * (0.4 if self.in_swamp() else 1.0)    # 沼では遅くなる
        self.v = float(np.clip(self.v + dv, -vmax, vmax))
        self.w = float(np.clip(w_cmd, -c.w_max, c.w_max))
        slip = 1 + self.rng.normal(0, c.slip_noise)
        ds = self.v * dt * slip
        climb = 1.0              # 車輪が進んだ距離に対する、水平に進んだ距離
        if self.slope is not None:
            climb = math.cos(self.pitch) * (1 - abs(self.rng_slope.normal(0, c.slope_slip)))
        ds *= climb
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
        self._settle()
        # オドメトリ: 距離はエンコーダー(倍率誤差+ノイズ)、向きはジャイロ(バイアス)
        ods = ds / climb * self.scale + self.rng.normal(0, c.odo_noise * math.sqrt(abs(ds) + 1e-12))
        odth = dth + self.bias * dt
        ox, oy, oth = self.odo
        self.odo = np.array([ox + ods * math.cos(oth + odth / 2), oy + ods * math.sin(oth + odth / 2), oth + odth])

    def _hits(self, x, y):
        return self.solids[self.f].hits(x, y, self.cfg.radius)

    def _settle(self):
        """今の位置から、階・乗っている坂・高さ・傾きを決める。"""
        if not self.maze.slopes:
            return
        x, y, th = self.pose
        a = self.cfg.axle
        front, rear = (x + a * math.cos(th), y + a * math.sin(th)), (x - a * math.cos(th), y - a * math.sin(th))

        def slope_under(px, py):
            return self.maze.slope_at(int(px // TILE), int(py // TILE), self.f)
        here = slope_under(x, y)
        if here is not None:
            self.f = here.floor + int(here.along(x, y) >= here.length / 2)
        self.slope = here or slope_under(*front) or slope_under(*rear)
        if self.slope is None:
            self.z, self.pitch = ground_height(self.maze, None, self.f, x, y), 0.0
            return
        zf, zr = (ground_height(self.maze, self.slope, self.f, *p) for p in (front, rear))
        self.z = (zf + zr) / 2
        self.pitch = math.atan2(zf - zr, 2 * a)
        if self.slope.kind == "stairs" and self.pitch != 0.0:
            self.pitch += self.rng_slope.normal(0, self.cfg.stairs_pitch)

    def imu_pitch(self):
        return self.pitch + self.pitch_bias + self.rng_slope.normal(0, self.cfg.pitch_noise)

    def cell(self):
        return int(self.pose[0] // TILE), int(self.pose[1] // TILE), self.f

    def in_swamp(self):
        c = self.cell()
        return self.maze.inside(*c) and self.maze.tile(*c) == "swamp"

    def floor_black(self):
        """床センサー(ロボット前寄りの1点)が黒タイルの上か。"""
        x, y, th = self.pose
        px, py = x + 0.06 * math.cos(th), y + 0.06 * math.sin(th)
        i, j = int(px // TILE), int(py // TILE)
        if not self.maze.inside(i, j, self.f):
            return False
        # タイルの縁 2cm は判定しない(境界のまたぎ)
        fx, fy = px / TILE - i, py / TILE - j
        inner = 0.07 < fx < 0.93 and 0.07 < fy < 0.93
        return inner and self.maze.tile(i, j, self.f) == "black"


@dataclass
class SimStats:
    t: float = 0.0
    moves: int = 0
    collisions: int = 0
    wall_errors: int = 0
    walls_checked: int = 0
    floor_errors: int = 0        # 違う階にいると思って止まった回数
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
        self.lidar = SimLidar(None, self.cfg.lidar, self.rng)
        self._scenes = {}
        self.ex = Explorer(planner, self.cfg.lidar, self.cfg.control, self.lidar.n)
        self.frame = Frame(maze)
        self.t = 0.0
        self.time_limit = time_limit
        self.stats = SimStats()
        self.last_scan = None
        self.trail = []
        self._checked = 0
        self.ex.on_odometry(0.0, self.robot.odo, self.robot.imu_pitch())

    def _scene(self):
        r = self.robot
        key = (r.f, None) if r.slope is None else (None, r.slope)
        if key not in self._scenes:
            self._scenes[key] = Scene(self.maze, r.solids, r.f, r.slope)
        return self._scenes[key]

    def step(self):
        """dt だけ進める。終わったら False。"""
        if self.stats.done:
            return False
        dt = self.cfg.dt
        v, w = self.ex.command()
        self.robot.step(dt, v, w)
        self.t += dt
        self.ex.on_odometry(self.t, self.robot.odo, self.robot.imu_pitch())
        self.lidar.scene = self._scene()
        scan = self.lidar.step(self.robot.pose, self.t - dt, dt, self.robot.z, self.robot.pitch)
        if scan is not None:
            self.last_scan = scan
            self.ex.on_scan(scan)
        self.ex.on_floor(self.robot.floor_black())
        x, y = self.robot.pose[:2]
        if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > 0.01:
            self.trail.append((x, y, self.robot.f))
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
            s.floor_errors += tc[2] != self.robot.f
            if not self.maze.inside(*tc):
                # 自己位置を見失って迷路の外のタイルにいると思っている: 全部まちがい
                s.walls_checked += len(dec)
                s.wall_errors += len(dec)
                s.errors.append((round(self.t, 1), tc, "迷路の外", None, None))
                continue
            for d, v in dec.items():
                truth = self.maze.has_wall(*tc[:2], self.frame.dir_to_true(d), tc[2])
                s.walls_checked += 1
                if v is None or v != truth:
                    s.wall_errors += 1
                    s.errors.append((round(self.t, 1), tc, "NESW"[self.frame.dir_to_true(d)], v, truth))

    def _finish(self):
        s = self.stats
        s.done = True
        s.returned = self.ex.state == "DONE" and self.ex.cur == self.ex.k.start and self.robot.cell() == self.maze.start
        reach = self.maze.reachable()
        seen = {self.frame.cell_to_true(c) for c in self.ex.k.visited}
        s.coverage = len(seen & reach) / len(reach)

    def run(self, max_time=None):
        if max_time:
            self.time_limit = max_time
        while self.step():
            pass
        return self.stats
