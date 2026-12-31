"""LiDAR の処理(担当アルゴリズム本体)。

地図座標系: スタートマスの中心が原点、スタート時のロボット正面が +y(北)。
マス (i, j) の中心は (i*TILE, j*TILE)、マスの境界線(=壁の中心線)は (k+0.5)*TILE。

1. scan_to_map    : スキャンを地図座標の点群にする(移動中の歪みと、坂の上での傾きも補正)
2. grid_correction: 「迷路の壁は 30cm 格子上で縦か横」という前提で向きと位置のずれを推定
3. detect_walls   : マスの各辺について、壁に当たった点と辺を素通りした光線を数えて壁の有無を判定
4. find_passage   : 次のマスまでに障害物があれば、よけて通る道筋を探す
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

from .config import TILE, WALL_T, ControlConfig, LidarConfig
from .maze import shift_candidates

DX = (0, 1, 0, -1)
DY = (1, 0, -1, 0)
HALF_T = WALL_T / 2
FLAT = math.radians(4.0)          # これより小さい傾きは IMU の誤差とみなす
Z_MIN, Z_MAX = 0.03, 0.145        # 傾いているとき、この高さの点だけを壁とみなす(床や壁の上を除く)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------- 1. 点群化
def scan_to_map(scan, pose_at, lidar: LidarConfig, max_range=4.0, pitch_at=None):
    """scan の各点を地図座標へ。pose_at(times) は各時刻のロボット姿勢 (N,3) を返す関数。
    pitch_at(times) は前上がりの傾き。傾いている間の点は、水平に直して高さが壁の範囲の点だけを残す。
    戻り値: 有効点 (M,2) と、その点を測ったときのセンサー位置 (M,2)。順序はスキャン順。"""
    ok = np.isfinite(scan.ranges) & (scan.ranges < max_range)
    r = scan.ranges[ok]
    a = scan.angles[ok]
    t = scan.times[ok]
    if pitch_at is not None:
        p = pitch_at(t)
        p = np.where(np.abs(p) < FLAT, 0.0, p)
        if np.any(p):
            b = lidar.mount_yaw + a
            fwd, left, z = r * np.cos(b) * np.cos(p), r * np.sin(b), lidar.mount_z + r * np.cos(b) * np.sin(p)
            keep = (z > Z_MIN) & (z < Z_MAX)
            r, a, t = np.hypot(fwd, left)[keep], (np.arctan2(left, fwd) - lidar.mount_yaw)[keep], t[keep]
    poses = pose_at(t)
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
    sure: tuple = (False, False)   # x, y それぞれ、coarse の中の線の過半数がこの補正に合っているか

    @property
    def ok(self):
        return self.n_lines >= 8


def _face(coord, robot_coord):
    """座標 coord の近くの格子線 → ロボット側の壁面の座標。"""
    k = np.round(coord / TILE - 0.5)
    g = (k + 0.5) * TILE
    return g + np.sign(robot_coord - g) * HALF_T


def _main_shift(res, reach, width=0.015):
    """格子線からのずれ res のうち、多くの点がそろっている値。
    障害物の面や坂の面は格子線に乗らず、関係のない値にそろう。オドメトリのずれは小さいはずなので、
    0 に近いまとまりを優先する(0 から離れるほど点数を割り引く)。"""
    r = np.sort(res[np.abs(res) < reach])
    if len(r) < 5:
        return None
    n = np.searchsorted(r, r + width, "right") - np.searchsorted(r, r - width, "left")
    c = r[np.argmax(n * np.exp(-0.5 * (r / (0.4 * reach)) ** 2))]
    near = r[np.abs(r - c) < width]
    return float(np.median(near)) if len(near) >= 5 else None


def grid_correction(pts, robot_xy, iters=2, coarse=0.12, fine=0.03, limit=(None, None)):
    """地図座標の点群 pts が格子に合うような (向き, x, y) の補正量を返す。
    ずれが ±(TILE/2 - tol) を超えると隣の格子線に合ってしまうので、オドメトリが
    1マスの移動で数cm以内に収まっている前提。
    位置は、まず ±coarse の点で大まかに合わせ、次に ±fine の点で細かく合わせる。
    limit (x, y) を渡すと、その軸の coarse をそこまで狭める(障害物や坂の面に合わせないため)。"""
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
        reach = coarse if limit[axis] is None else min(coarse, limit[axis])
        good = np.abs(res) < reach
        shift = _main_shift(res, reach)
        if shift is None:
            continue
        res2 = v - shift - _face(v - shift, robot_xy[axis] - shift)
        good2 = np.abs(res2) < fine
        if good2.sum() >= 5:
            shift += float(np.median(res2[good2]))
            good = good2
        setattr(out, name, -shift)
        most = 2 * (np.abs(res - shift) < fine).sum() > (np.abs(res) < coarse).sum()
        out.sure = (bool(most), out.sure[1]) if axis == 0 else (out.sure[0], bool(most))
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
    i, j = cell[:2]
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


# ---------------------------------------------------------------- 4. 障害物
@dataclass
class Passage:
    path: list                 # 通る点 [(前, 右), ...](マス中心が原点。先頭は今いる所)
    shift: float = 0.0         # 中心線からの横ずらし量(右が +)
    points: int = 0            # 障害物らしい点の数
    ramp: bool = False         # 次のマスの奥に、幅いっぱいの面が見える(急な上り坂か、位置のずれで近く見えた奥の壁)


def _dist_to_path(P, path):
    """点群 P (N,2) から折れ線 path までの距離。"""
    best = np.full(len(P), np.inf)
    for a, b in zip(path[:-1], path[1:]):
        a, b = np.array(a), np.array(b)
        ab = b - a
        t = np.clip(((P - a) @ ab) / max(float(ab @ ab), 1e-12), 0, 1)
        best = np.minimum(best, np.linalg.norm(P - a - t[:, None] * ab, axis=1))
    return best


def find_passage(pts, pose, cell, d, ctrl: ControlConfig, margin=None, scans=1):
    """cell から d の隣のマスまで、障害物をよけて進める道筋を探す。通れなければ None。

    ファームウェアの analyzePassage と同じく、中心線から近い順に横ずらし量を試す。
    ずらすときは、斜めに進んで目標の線に乗ってから、まっすぐ進む。斜めの角度は 35° から試し、
    障害物がすぐ横にあって近づきすぎるときは 60°、真横(90°)も試す。
    scans は pts に入っている周の数。1 周あたり 3 点より少なければノイズとみなす。"""
    need = ctrl.robot_radius + (ctrl.obstacle_margin if margin is None else margin)
    u, r = np.array([DX[d], DY[d]], float), np.array([DY[d], -DX[d]], float)
    c = np.array(cell[:2], float) * TILE
    here = (float((pose[:2] - c) @ u), float((pose[:2] - c) @ r))
    P = np.column_stack([(pts - c) @ u, (pts - c) @ r])
    # 左右の壁の面(中心線から 14.4cm)は除く
    P = P[(np.abs(P[:, 1]) < TILE / 2 - HALF_T - 0.014) & (P[:, 0] > here[0] - 0.06) & (P[:, 0] < TILE + need + 0.01)]
    out = Passage([here, (TILE, 0.0)], points=len(P))
    far = P[:, 0] > TILE + 0.05
    if far.any() and len(np.unique((P[far, 1] + 0.15) // 0.02)) >= 10:
        out.ramp = True
        P = P[~far]
    min_points = 3 * scans
    if len(P) < min_points:
        if abs(here[1]) >= 0.02:
            out.path = _shifted_path(here, 0.0)
        return out
    start = np.linalg.norm(P - here, axis=1)
    for s in sorted(shift_candidates(ctrl.max_shift), key=lambda s: (round(abs(s), 3), abs(s - here[1]))):
        paths = [_shifted_path(here, s, deg) for deg in (35, 60, 90)] if abs(s - here[1]) > 0.006 else [[here, (TILE, s)]]
        for path in paths:
            dist = _dist_to_path(P, path)
            # もともと近くにある点は、それ以上近づかなければよい
            if ((dist < need) & (dist < start - 0.003)).sum() < min_points:
                out.path, out.shift = path, s
                return out
    return None


def _shifted_path(here, s, deg=35):
    a = here[0] + abs(s - here[1]) / math.tan(math.radians(deg))
    return [here, (a, s), (TILE, s)]


# ---------------------------------------------------------------- 姿勢の追跡
class Localizer:
    """オドメトリで姿勢を積算し、スキャンごとに grid_correction で補正する。

    位置を直せる量は、最後に直してから進んだ距離に応じて決める(TRUST + DRIFT * 距離)。
    少ししか進んでいないのに大きくずれて見えるなら、それは壁ではなく障害物や坂の面なので合わせない。"""
    TRUST = 0.04       # [m]
    DRIFT = 0.10       # [m/m] オドメトリのずれの見積もり


    def __init__(self, lidar: LidarConfig, history=400):
        self.lidar = lidar
        self.pose = np.zeros(3)
        self.pose[2] = math.pi / 2
        self._odo_prev = None
        self._hist_t = []
        self._hist_p = []
        self._hist_pitch = []
        self._hist_len = history
        self._since_fix = np.array([0.5, 0.5])     # x, y それぞれ、最後に直してから進んだ距離(最初は置き方のずれの分)
        self.last_corr: Correction | None = None
        self.last_pts = np.zeros((0, 2))
        self.last_sensors = np.zeros((0, 2))

    def reset(self, pose=(0.0, 0.0, math.pi / 2)):
        self.pose = np.array(pose, float)
        self._odo_prev = None
        self._hist_t.clear()
        self._hist_p.clear()
        self._hist_pitch.clear()
        self._since_fix[:] = 0.5

    def odometry(self, t, odo, pitch=0.0):
        """odo: エンコーダー+IMU で積算した姿勢 (x, y, θ)。差分だけを使う。pitch は前上がりの傾き。"""
        odo = np.asarray(odo, float)
        if self._odo_prev is not None:
            d = odo - self._odo_prev
            th0 = self._odo_prev[2]
            # オドメトリ座標の移動量をロボット座標に直してから地図座標へ
            fx = math.cos(th0) * d[0] + math.sin(th0) * d[1]
            fy = -math.sin(th0) * d[0] + math.cos(th0) * d[1]
            if abs(pitch) >= FLAT:
                fx *= math.cos(pitch)            # 坂の上では水平に進んだ分だけ
            th = self.pose[2]
            self.pose[0] += math.cos(th) * fx - math.sin(th) * fy
            self.pose[1] += math.sin(th) * fx + math.cos(th) * fy
            self._since_fix += math.hypot(fx, fy)
            self.pose[2] = wrap(th + wrap(d[2]))
        self._odo_prev = odo
        self._hist_t.append(t)
        self._hist_p.append(self.pose.copy())
        self._hist_pitch.append(pitch)
        if len(self._hist_t) > self._hist_len:
            del self._hist_t[0], self._hist_p[0], self._hist_pitch[0]

    def pose_at(self, times):
        if len(self._hist_t) < 2:
            return np.tile(self.pose, (len(times), 1))
        T = np.array(self._hist_t)
        P = np.array(self._hist_p)
        th = np.unwrap(P[:, 2])
        out = np.column_stack([np.interp(times, T, P[:, 0]), np.interp(times, T, P[:, 1]),
                               np.interp(times, T, th)])
        return out

    def pitch_at(self, times):
        if len(self._hist_t) < 2:
            return np.zeros(len(times))
        return np.interp(times, self._hist_t, self._hist_pitch)

    def update_scan(self, scan, gain=0.8, hold_axis=None):
        """1周分の点で姿勢を直す。hold_axis (0=x, 1=y) の位置は直さない(坂の上で進む向き)。"""
        pts, sens = scan_to_map(scan, self.pose_at, self.lidar, pitch_at=self.pitch_at)
        corr = grid_correction(pts, self.pose[:2], limit=self.TRUST + self.DRIFT * self._since_fix)
        self.last_corr = corr
        if corr.ok:
            dth = gain * corr.dtheta
            dx = gain * (corr.dx or 0.0) if hold_axis != 0 else 0.0
            dy = gain * (corr.dy or 0.0) if hold_axis != 1 else 0.0
            self._shift(dx, dy, dth)
            for axis, v in enumerate((corr.dx, corr.dy)):
                if v is not None and corr.sure[axis] and axis != hold_axis:
                    self._since_fix[axis] = (1 - gain) * abs(v) / self.DRIFT      # 直し残した分は次も直せるように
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
        P = np.array(self._hist_p + [self.pose])
        X, Y = P[:, 0] - rx, P[:, 1] - ry
        P = np.column_stack([rx + c * X - s * Y + dx, ry + s * X + c * Y + dy, wrap(P[:, 2] + dth)])
        self._hist_p = list(P[:-1])
        self.pose = P[-1].copy()

    def cell(self):
        return (int(round(self.pose[0] / TILE)), int(round(self.pose[1] / TILE)))
