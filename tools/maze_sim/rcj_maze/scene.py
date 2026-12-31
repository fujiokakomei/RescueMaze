"""シミュレーター側の立体の計算: LiDAR の光線が何に当たるか、ロボットが何にぶつかるか。

迷路は平面のデータ(maze.py)だが、坂の上ではロボットが傾き、LiDAR の光線も傾く。そこで壁・障害物に高さを持たせ、
「水平に d 進むと高さが m*d 変わる光線」との当たりを調べる(2.5 次元)。これで次のことが再現される:
  - 平らな所から上り坂を見ると、LiDAR の高さ(11cm)で坂の面に当たる(格子線に乗らない「壁」に見える)
  - 坂の上からは、下の床に当たる点や、壁の上を越えて何にも当たらない光線が出る
"""
from __future__ import annotations

import math

import numpy as np

from .config import FLOOR_H, TILE, WALL_H, WALL_T
from .lidar import raycast, raycast_round
from .maze import DX, DY, Maze, Slope


def ground_height(maze: Maze, slope: Slope | None, f, x, y):
    """床の高さ [m]。slope は今いる(または足をかけている)坂。"""
    if slope is None:
        return f * FLOOR_H
    u = min(max(slope.along(x, y) / slope.length, 0.0), 1.0)
    return (slope.floor + u) * FLOOR_H


class Solids:
    """f 階の壁と障害物(当たり判定用)。"""

    def __init__(self, maze: Maze, f):
        obs = maze.floors[f].obstacles
        self.boxes = np.vstack([maze.wall_boxes(f), np.array([o.box for o in obs if not o.round]).reshape(-1, 4)])
        self.rounds = np.array([(o.x, o.y, o.w / 2) for o in obs if o.round], dtype=float).reshape(-1, 3)

    def hits(self, x, y, radius):
        b, c = self.boxes, self.rounds
        px = np.clip(x, b[:, 0], b[:, 2])
        py = np.clip(y, b[:, 1], b[:, 3])
        if np.any((px - x) ** 2 + (py - y) ** 2 < radius ** 2):
            return True
        return bool(len(c)) and bool(np.any(np.hypot(c[:, 0] - x, c[:, 1] - y) < c[:, 2] + radius))


class Scene:
    """LiDAR から見える物。平らな所では f 階だけ、坂の上(slope)ではつながっている両方の階。"""

    def __init__(self, maze: Maze, solids, f, slope: Slope | None = None):
        fs = [f] if slope is None else [slope.floor, slope.floor + 1]
        self.boxes = np.vstack([solids[k].boxes for k in fs])
        self.rounds = np.vstack([solids[k].rounds for k in fs])
        lo = [np.full(len(solids[k].boxes), k * FLOOR_H) for k in fs]
        lo_r = [np.full(len(solids[k].rounds), k * FLOOR_H) for k in fs]
        self.z_boxes, self.z_rounds = np.concatenate(lo), np.concatenate(lo_r)
        self.slope = slope
        self.ramps = [s for s in maze.slopes if s.floor in fs]

    def cast(self, ox, oy, oz, az, m, rmax):
        """(ox, oy, oz) から水平の向き az・傾き m で飛ばした光線が当たるまでの水平距離と、入射余弦。
        m が None なら水平の光線。"""
        zb = None if m is None else (oz, m, self.z_boxes, self.z_boxes + WALL_H)
        r, cosi = raycast(ox, oy, az, self.boxes, rmax, zb)
        if len(self.rounds):
            zr = None if m is None else (oz, m, self.z_rounds, self.z_rounds + WALL_H)
            r2, cos2 = raycast_round(ox, oy, az, self.rounds, zr)
            r, cosi = np.where(r2 < r, r2, r), np.where(r2 < r, cos2, cosi)
        mm = np.zeros_like(az) if m is None else m
        for d, c in self._ground_hits(ox, oy, oz, az, mm):
            r, cosi = np.where(d < r, d, r), np.where(d < r, c, cosi)
        return np.where(r <= rmax, r, np.inf), cosi

    def _ground_hits(self, ox, oy, oz, az, m):
        """坂の面と床に当たる光線。"""
        for s in self.ramps:
            g = FLOOR_H / s.length
            u0 = s.along(ox, oy)
            du = np.cos(az) * DX[s.dir] + np.sin(az) * DY[s.dir]
            cx, cy = Maze.cell_center(s.x, s.y)
            v0 = (ox - cx) * DY[s.dir] - (oy - cy) * DX[s.dir]
            dv = np.cos(az) * DY[s.dir] - np.sin(az) * DX[s.dir]
            z0 = s.floor * FLOOR_H

            def grazing(slope_of_ground):
                k = np.abs(m - slope_of_ground)
                return k / np.sqrt(1 + k ** 2)
            with np.errstate(divide="ignore", invalid="ignore"):
                d = (z0 + g * u0 - oz) / (m - g * du)                    # 坂の面
                u, v = u0 + d * du, v0 + d * dv
                on = (d > 1e-6) & (u >= 0) & (u <= s.length) & (np.abs(v) <= (TILE - WALL_T) / 2)
                yield np.where(on, d, np.inf), grazing(g * du)
                if s is self.slope:
                    for z, side in ((z0, -1), (z0 + FLOOR_H, 1)):        # 坂の手前と先の平らな床
                        d = (z - oz) / m
                        u = u0 + d * du
                        on = (d > 1e-6) & ((u < 0) if side < 0 else (u > s.length))
                        yield np.where(on, d, np.inf), grazing(0.0)


def tilt_rays(theta, pitch, sensor_angles):
    """傾いたロボットの LiDAR の光線。戻り値: 水平の向き、水平 1m あたりの高さの変化、水平距離/測った距離。"""
    c, s = np.cos(sensor_angles), np.sin(sensor_angles)
    fwd = c * math.cos(pitch)
    q = np.hypot(fwd, s)
    return theta + np.arctan2(s, fwd), c * math.sin(pitch) / q, q
