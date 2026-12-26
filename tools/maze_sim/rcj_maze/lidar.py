"""LiDAR スキャンの共通形式と、シミュレーター用の仮想 T-mini Plus、実機ドライバー。

Scan の角度はセンサー座標系: 0 = センサー正面、反時計回りが正 [rad]。
距離は [m]、無効点は NaN。times は各点の取得時刻 [s]。
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass

import numpy as np

from .config import LidarConfig


@dataclass
class Scan:
    angles: np.ndarray
    ranges: np.ndarray
    times: np.ndarray
    stamp: float                 # 1周の最後の点の時刻
    intensities: np.ndarray | None = None
    freq: float | None = None    # センサーが報告した回転数

    @property
    def valid(self):
        return np.isfinite(self.ranges)


# ---------------------------------------------------------------- 仮想 LiDAR
def raycast(ox, oy, angles, boxes, rmax):
    """原点 (ox, oy) から angles 方向に飛ばした光線が矩形群に最初に当たる距離と入射余弦。"""
    dx = np.cos(angles)[:, None]
    dy = np.sin(angles)[:, None]
    if len(boxes) == 0:
        n = len(angles)
        return np.full(n, np.inf), np.ones(n)
    x0, y0, x1, y1 = (boxes[:, k][None, :] for k in range(4))
    with np.errstate(divide="ignore", invalid="ignore"):
        tx0 = (x0 - ox) / dx
        tx1 = (x1 - ox) / dx
        ty0 = (y0 - oy) / dy
        ty1 = (y1 - oy) / dy
    tminx = np.fmin(tx0, tx1)
    tmaxx = np.fmax(tx0, tx1)
    tminy = np.fmin(ty0, ty1)
    tmaxy = np.fmax(ty0, ty1)
    # dx==0 / dy==0 の時は、その軸の範囲内なら制約なし
    inx = (ox >= x0) & (ox <= x1)
    iny = (oy >= y0) & (oy <= y1)
    zx = dx == 0
    zy = dy == 0
    tminx = np.where(zx, np.where(inx, -np.inf, np.inf), tminx)
    tmaxx = np.where(zx, np.where(inx, np.inf, -np.inf), tmaxx)
    tminy = np.where(zy, np.where(iny, -np.inf, np.inf), tminy)
    tmaxy = np.where(zy, np.where(iny, np.inf, -np.inf), tmaxy)
    tenter = np.maximum(tminx, tminy)
    texit = np.minimum(tmaxx, tmaxy)
    hit = (tenter <= texit) & (tenter > 1e-9)
    t = np.where(hit, tenter, np.inf)
    k = np.argmin(t, axis=1)
    r = t[np.arange(len(angles)), k]
    # 入射角: どちらの面に入ったか
    hit_x_face = tminx[np.arange(len(angles)), k] >= tminy[np.arange(len(angles)), k]
    cosi = np.where(hit_x_face, np.abs(dx[:, 0]), np.abs(dy[:, 0]))
    r = np.where(r <= rmax, r, np.inf)
    return r, cosi


class SimLidar:
    """回転しながら1点ずつ測る T-mini Plus を模擬する(移動中のスキャンの歪みも再現)。"""

    def __init__(self, boxes, cfg: LidarConfig, rng: np.random.Generator):
        self.boxes = boxes
        self.cfg = cfg
        self.rng = rng
        self.n = int(round(cfg.sample_rate / cfg.freq))
        self.phase = 0          # 次に測る点の番号
        self.t_next = 0.0
        self._buf = []          # (angle, range, time)
        self.last: Scan | None = None

    def set_boxes(self, boxes):
        self.boxes = boxes

    def step(self, pose, t0, dt):
        """時刻 [t0, t0+dt) の間に測る点を、その間のロボット姿勢 pose で計算する。
        1周終わったら Scan を返す。"""
        c = self.cfg
        if self.t_next < t0:
            self.t_next = t0
        k = 0
        while self.t_next + k / c.sample_rate < t0 + dt:
            k += 1
        if k == 0:
            return None
        idx = (self.phase + np.arange(k)) % self.n
        times = self.t_next + np.arange(k) / c.sample_rate
        # 実機と同じく時計回りに回る: センサー角は 0, -Δ, -2Δ, ...
        sens = -2 * math.pi * idx / self.n
        x, y, th = pose
        mx = x + c.mount_x * math.cos(th) - c.mount_y * math.sin(th)
        my = y + c.mount_x * math.sin(th) + c.mount_y * math.cos(th)
        world = th + c.mount_yaw + sens
        r, cosi = raycast(mx, my, world, self.boxes, c.range_max)
        r = r + self.rng.normal(0, 1, k) * (c.sigma_abs + c.sigma_rel * np.where(np.isfinite(r), r, 0))
        r = np.round(r * 1000) / 1000                       # 実機は 1mm 単位
        p_drop = c.dropout + c.grazing_dropout * (1 - cosi) ** 4
        r = np.where((self.rng.random(k) < p_drop) | (r < c.range_min) | ~np.isfinite(r), np.nan, r)
        out = None
        for i in range(k):
            self._buf.append((sens[i], r[i], times[i]))
            if idx[i] == self.n - 1:
                a, rr, tt = (np.array(v) for v in zip(*self._buf))
                out = Scan(a, rr, tt, float(tt[-1]), freq=c.freq)
                self._buf = []
        self.phase = (self.phase + k) % self.n
        self.t_next += k / c.sample_rate
        if out is not None:
            self.last = out
        return out


# ---------------------------------------------------------------- 実機ドライバー
class TminiPlus:
    """YDLIDAR T-mini Plus (230400bps, 強度8bit・1点3バイト) を別スレッドで読み、
    1周ごとの Scan を最新値として保持する。

    clockwise: センサーの角度が時計回りに増える(YDLIDAR の仕様)。
    angle_offset: センサー0°がロボット正面から何度ずれているか [rad, CCW+]。
    """

    BAUD = 230400

    def __init__(self, port="COM11", angle_offset=0.0, clockwise=True, on_scan=None):
        self.port = port
        self.angle_offset = angle_offset
        self.clockwise = clockwise
        self.on_scan = on_scan
        self.latest: Scan | None = None
        self.stats = dict(packets=0, bad=0, scans=0)
        self.error = None
        self._stop = threading.Event()
        self._th = None
        self._ser = None

    # -- 単発コマンド --
    @staticmethod
    def query(port, cmd, size, timeout=1.0):
        import serial
        with serial.Serial(port, TminiPlus.BAUD, timeout=timeout) as s:
            s.dtr = False
            s.write(b"\xA5\x65")
            time.sleep(0.2)
            s.reset_input_buffer()
            s.write(bytes((0xA5, cmd)))
            return s.read(size)

    @classmethod
    def health(cls, port):
        """戻り値: (正常か, 生データ)"""
        b = cls.query(port, 0x91, 10)
        return (len(b) == 10 and b[7] == 0), b

    def start(self):
        import serial
        self._ser = serial.Serial(self.port, self.BAUD, timeout=0.1)
        self._ser.dtr = False
        try:
            self._ser.set_buffer_size(rx_size=262144)
        except Exception:
            pass
        self._ser.write(b"\xA5\x65")
        time.sleep(0.1)
        self._ser.reset_input_buffer()
        self._ser.write(b"\xA5\x60")
        self._stop.clear()
        self._th = threading.Thread(target=self._run, daemon=True)
        self._th.start()

    def stop(self):
        self._stop.set()
        if self._th:
            self._th.join(timeout=2)
        if self._ser:
            try:
                self._ser.write(b"\xA5\x65")
                time.sleep(0.1)
                self._ser.close()
            except Exception:
                pass
        self._ser = None

    def _run(self):
        try:
            while not self._stop.is_set():
                data = self._ser.read(self._ser.in_waiting or 1)
                if data:
                    self.feed(data, time.monotonic())
        except Exception as e:  # 抜けた・権限など
            self.error = f"{type(e).__name__}: {e}"

    def feed(self, data, now):
        """受信したバイト列を解析する(シリアルなしでも、保存したデータで試せる)。"""
        if not hasattr(self, "_buf"):
            self._buf = bytearray()
            self._ring = dict(a=[], r=[], i=[])
            self._freq = None
        buf = self._buf
        buf += data
        pos = 0
        while len(buf) - pos >= 10:
            if buf[pos] != 0xAA or buf[pos + 1] != 0x55:
                pos += 1
                continue
            cnt = buf[pos + 3]
            size = 10 + 3 * cnt
            if len(buf) - pos < size:
                break
            p = bytes(buf[pos:pos + size])
            if not self._checksum_ok(p):
                self.stats["bad"] += 1
                pos += 2
                continue
            pos += size
            self.stats["packets"] += 1
            if p[2] & 1:  # 1周の始まり
                if len(self._ring["a"]) > 50:
                    self._emit(self._ring, self._freq, now)
                self._ring = dict(a=[], r=[], i=[])
                self._freq = (p[2] >> 1) / 10 or None
                continue
            fsa = (p[4] | p[5] << 8) >> 1
            lsa = (p[6] | p[7] << 8) >> 1
            a0 = fsa / 64.0
            diff = (lsa - fsa) / 64.0
            if diff < 0:
                diff += 360.0
            ring = self._ring
            for k in range(cnt):
                o = 10 + 3 * k
                ring["a"].append(a0 + (diff * k / (cnt - 1) if cnt > 1 else 0.0))
                dist = ((p[o + 1] | p[o + 2] << 8) >> 2) / 1000.0
                ring["r"].append(dist if dist > 0 else math.nan)
                ring["i"].append(p[o])
        del buf[:pos]

    @staticmethod
    def _checksum_ok(p):
        x = 0x55AA
        for o in (2, 4, 6):
            x ^= p[o] | p[o + 1] << 8
        for o in range(10, len(p), 3):
            x ^= p[o] ^ (p[o + 1] | p[o + 2] << 8)
        return x == (p[8] | p[9] << 8)

    def _emit(self, ring, freq, now):
        deg = np.array(ring["a"])
        sign = -1.0 if self.clockwise else 1.0
        ang = np.radians(deg) * sign + self.angle_offset
        ang = (ang + math.pi) % (2 * math.pi) - math.pi
        n = len(deg)
        period = 1.0 / freq if freq else n / 4000.0
        times = now - period + np.arange(n) * period / n
        s = Scan(ang, np.array(ring["r"], float), times, now, np.array(ring["i"]), freq)
        self.latest = s
        self.stats["scans"] += 1
        if self.on_scan:
            self.on_scan(s)
