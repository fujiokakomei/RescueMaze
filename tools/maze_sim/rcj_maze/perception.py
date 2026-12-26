"""LiDAR の処理(担当アルゴリズム本体)。

地図座標系: スタートマスの中心が原点、スタート時のロボット正面が +y(北)。
マス (i, j) の中心は (i*TILE, j*TILE)、マスの境界線(=壁の中心線)は (k+0.5)*TILE。

1. scan_to_map    : スキャンを地図座標の点群にする(移動中の歪みも姿勢履歴で補正)
2. grid_correction: 「迷路の壁は 30cm 格子上で縦か横」という前提で向きと位置のずれを推定
3. detect_walls   : マスの各辺について、壁に当たった点と辺を素通りした光線を数えて壁の有無を判定
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

from .config import TILE, WALL_T, LidarConfig

DX = (0, 1, 0, -1)
DY = (1, 0, -1, 0)
HALF_T = WALL_T / 2


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------- 1. 点群化
def scan_to_map(scan, pose_at, lidar: LidarConfig, max_range=4.0):
    """scan の各点を地図座標へ。pose_at(times) は各時刻のロボット姿勢 (N,3) を返す関数。
    戻り値: 有効点 (M,2) と、その点を測ったときのセンサー位置 (M,2)。順序はスキャン順。"""
    ok = np.isfinite(scan.ranges) & (scan.ranges < max_range)
    r = scan.ranges[ok]
    a = scan.angles[ok]
    poses = pose_at(scan.times[ok])
    x, y, th = poses[:, 0], poses[:, 1], poses[:, 2]
    c, s = np.cos(th), np.sin(th)
    sx = x + lidar.mount_x * c - lidar.mount_y * s
    sy = y + lidar.mount_x * s + lidar.mount_y * c
    ang = th + lidar.mount_yaw + a
    pts = np.column_stack([sx + r * np.cos(ang), sy + r * np.sin(ang)])
    return pts, np.column_stack([sx, sy])


# ---------------------------------------------------------------- 2. 格子合わせ
def local_lines(pts, win=15, max_gap=0.03, max_flat=0.004):
    """連続する win 点ごとに直線をあてはめる。戻り値: 中心 (M,2), 向き φ (M,), 重み (M,)"""
    if len(pts) < win + 1:
        return np.zeros((0, 2)), np.zeros(0), np.zeros(0)
    gaps = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    gap_ok = sliding_window_view(gaps < max_gap, win - 1).all(axis=1)
    W = sliding_window_view(pts, (win, 2))[:, 0]         # (M, win, 2)
    ctr = W.mean(axis=1)
    d = W - ctr[:, None, :]
    cxx = (d[..., 0] ** 2).mean(1)
    cyy = (d[..., 1] ** 2).mean(1)
    cxy = (d[..., 0] * d[..., 1]).mean(1)
    phi = 0.5 * np.arctan2(2 * cxy, cxx - cyy)
    tr = cxx + cyy
    det = cxx * cyy - cxy ** 2
    lam_max = tr / 2 + np.sqrt(np.maximum(tr ** 2 / 4 - det, 0))
    lam_min = tr - lam_max
    span = np.sqrt(np.maximum(lam_max, 0)) * 3.4     # おおよその長さ
    flat = np.sqrt(np.maximum(lam_min, 0))           # 直線からの外れ
    ok = gap_ok & (span > 0.015) & (flat < max_flat)
    return ctr[ok], phi[ok], span[ok]


@dataclass
class Correction:
    dtheta: float = 0.0
    dx: float | None = None
    dy: float | None = None
    n_lines: int = 0
    nx: int = 0
    ny: int = 0

    @property
    def ok(self):
        return self.n_lines >= 8


def _face(coord, robot_coord):
    """座標 coord の近くの格子線 → ロボット側の壁面の座標。"""
    k = np.round(coord / TILE - 0.5)
    g = (k + 0.5) * TILE
    return g + np.sign(robot_coord - g) * HALF_T


def grid_correction(pts, robot_xy, iters=2, coarse=0.12, fine=0.03):
    """地図座標の点群 pts が格子に合うような (向き, x, y) の補正量を返す。
    ずれが ±(TILE/2 - tol) を超えると隣の格子線に合ってしまうので、オドメトリが
    1マスの移動で数cm以内に収まっている前提。
    位置は、まず ±coarse の点で大まかに合わせ、次に ±fine の点で細かく合わせる。"""
    pts = np.asarray(pts, float)
    rx, ry = robot_xy
    out = Correction()
    total = 0.0
    for _ in range(iters):
        ctr, phi, w = local_lines(pts)
        out.n_lines = len(phi)
        if len(phi) < 8:
            return out
        # 縦横の壁は φ が 90° おきなので 4φ の平均方向で傾きを推定
        d = math.atan2(np.sum(w * np.sin(4 * phi)), np.sum(w * np.cos(4 * phi))) / 4
        total += d
        c, s = math.cos(-d), math.sin(-d)
        pts = np.column_stack([rx + c * (pts[:, 0] - rx) - s * (pts[:, 1] - ry),
                               ry + s * (pts[:, 0] - rx) + c * (pts[:, 1] - ry)])
    out.dtheta = -total
    ctr, phi, w = local_lines(pts)
    vert = np.abs(np.sin(phi)) > math.cos(math.radians(12))   # 縦の壁 → x が決まる
    horz = np.abs(np.cos(phi)) > math.cos(math.radians(12))   # 横の壁 → y が決まる
    for axis, sel, name in ((0, vert, "dx"), (1, horz, "dy")):
        v = ctr[sel, axis]
        if len(v) == 0:
            continue
        res = v - _face(v, robot_xy[axis])
        good = np.abs(res) < coarse
        if good.sum() < 5:
            continue
        shift = float(np.median(res[good]))
        res2 = v - shift - _face(v - shift, robot_xy[axis] - shift)
        good2 = np.abs(res2) < fine
        if good2.sum() >= 5:
            shift += float(np.median(res2[good2]))
            good = good2
        setattr(out, name, -shift)
        setattr(out, "nx" if axis == 0 else "ny", int(good.sum()))
    return out


# ---------------------------------------------------------------- 3. 壁判定
@dataclass
class WallObs:
    state: str          # "wall" / "open" / "unknown"
    hits: int
    passes: int
    expected: float


def detect_walls(pts, sensors, cell, n_per_rev, dirs=range(4), band=0.02, half_len=0.11):
    """マス cell の各辺 d について壁の有無を判定する。

    hits  : 壁面(ロボット側の面)から ±band 以内、かつ辺の中央部 ±half_len に当たった点
    passes: 辺の中央部を素通りして、その先で測れた光線
    角の付近(隣の壁の端面)を避けるため辺の両端 (TILE/2 - half_len) は使わない。"""
    i, j = cell
    res = {}
    for d in dirs:
        n = np.array([DX[d], DY[d]], float)
        a = np.array([-DY[d], DX[d]], float)
        c = np.array([i * TILE, j * TILE]) + n * TILE / 2
        u = (pts - c) @ n
        v = (pts - c) @ a
        us = (sensors - c) @ n
        vs = (sensors - c) @ a
        face = -HALF_T
        hit = (np.abs(u - face) < band) & (np.abs(v) < half_len)
        beyond = u > face + 0.03
        with np.errstate(divide="ignore", invalid="ignore"):
            vc = vs + (v - vs) * (face - us) / (u - us)
        pas = beyond & (us < face) & (np.abs(vc) < half_len)
        # 見込み角から期待される点数
        su, sv = float(np.mean(us)), float(np.mean(vs))
        dist = max(face - su, 1e-3)
        span = math.atan2(half_len - sv, dist) - math.atan2(-half_len - sv, dist)
        exp = span / (2 * math.pi) * n_per_rev
        h, p = int(hit.sum()), int(pas.sum())
        if h >= max(4, 0.3 * exp) and h >= 3 * p:
            st = "wall"
        elif p >= max(4, 0.3 * exp) and p >= 3 * h:
            st = "open"
        else:
            st = "unknown"
        res[d] = WallObs(st, h, p, exp)
    return res


# ---------------------------------------------------------------- 姿勢の追跡
class Localizer:
    """オドメトリで姿勢を積算し、スキャンごとに grid_correction で補正する。"""

    def __init__(self, lidar: LidarConfig, history=400):
        self.lidar = lidar
        self.pose = np.zeros(3)
        self.pose[2] = math.pi / 2
        self._odo_prev = None
        self._hist_t = []
        self._hist_p = []
        self._hist_len = history
        self.last_corr: Correction | None = None
        self.last_pts = np.zeros((0, 2))
        self.last_sensors = np.zeros((0, 2))

    def reset(self, pose=(0.0, 0.0, math.pi / 2)):
        self.pose = np.array(pose, float)
        self._odo_prev = None
        self._hist_t.clear()
        self._hist_p.clear()

    def odometry(self, t, odo):
        """odo: エンコーダー+IMU で積算した姿勢 (x, y, θ)。差分だけを使う。"""
        odo = np.asarray(odo, float)
        if self._odo_prev is not None:
            d = odo - self._odo_prev
            th0 = self._odo_prev[2]
            # オドメトリ座標の移動量をロボット座標に直してから地図座標へ
            fx = math.cos(th0) * d[0] + math.sin(th0) * d[1]
            fy = -math.sin(th0) * d[0] + math.cos(th0) * d[1]
            th = self.pose[2]
            self.pose[0] += math.cos(th) * fx - math.sin(th) * fy
            self.pose[1] += math.sin(th) * fx + math.cos(th) * fy
            self.pose[2] = wrap(th + wrap(d[2]))
        self._odo_prev = odo
        self._hist_t.append(t)
        self._hist_p.append(self.pose.copy())
        if len(self._hist_t) > self._hist_len:
            del self._hist_t[0], self._hist_p[0]

    def pose_at(self, times):
        if len(self._hist_t) < 2:
            return np.tile(self.pose, (len(times), 1))
        T = np.array(self._hist_t)
        P = np.array(self._hist_p)
        th = np.unwrap(P[:, 2])
        out = np.column_stack([np.interp(times, T, P[:, 0]), np.interp(times, T, P[:, 1]),
                               np.interp(times, T, th)])
        return out

    def update_scan(self, scan, gain=0.8):
        pts, sens = scan_to_map(scan, self.pose_at, self.lidar)
        corr = grid_correction(pts, self.pose[:2])
        self.last_corr = corr
        if corr.ok:
            dth = gain * corr.dtheta
            dx = gain * (corr.dx or 0.0)
            dy = gain * (corr.dy or 0.0)
            self._shift(dx, dy, dth)
            # 点群も同じだけ動かす(壁判定に使う)
            rx, ry = self.pose[0] - dx, self.pose[1] - dy
            c, s = math.cos(dth), math.sin(dth)
            for arr in (pts, sens):
                X = arr[:, 0] - rx
                Y = arr[:, 1] - ry
                arr[:, 0] = rx + c * X - s * Y + dx
                arr[:, 1] = ry + s * X + c * Y + dy
        self.last_pts, self.last_sensors = pts, sens
        return corr

    def _shift(self, dx, dy, dth):
        """現在の姿勢と履歴を同じだけずらす(過去の点の補正にも効くように)。"""
        rx, ry = self.pose[0], self.pose[1]
        c, s = math.cos(dth), math.sin(dth)
        for p in self._hist_p + [self.pose]:
            X, Y = p[0] - rx, p[1] - ry
            p[0] = rx + c * X - s * Y + dx
            p[1] = ry + s * X + c * Y + dy
            p[2] = wrap(p[2] + dth)

    def cell(self):
        return (int(round(self.pose[0] / TILE)), int(round(self.pose[1] / TILE)))
