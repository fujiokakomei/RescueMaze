"""坂・階段を通ったことを、車輪の移動量と IMU の傾きから見つける。

ファームウェアの teensy/src/core/SlopeTracker.hpp と同じ手順。ただし、ここではしきい値と比べる前に傾きをならす
(緩い階段は 9.5° しかなく、ガタついて一瞬でも 8° を下回るたびに判定がやり直しになるため)。
  高さ     = Σ 前進距離 × sin(傾き)。1階分の高さで割って四捨五入したものが階の変化
  坂に入った = |傾き| >= tilt_enter が tilt_enter_s 続いた
  抜けた    = |傾き| <  tilt_exit が flat_confirm_s かつ flat_confirm_m 続いた
  階段か坂か = 1 回ごとの傾きの変化の平均が stairs_roughness より大きければ階段
"""
from __future__ import annotations

import math

from .config import FLOOR_H, ControlConfig


class SlopeTracker:
    def __init__(self, c: ControlConfig):
        self.c = c
        self.reset()

    def reset(self):
        self.state = "flat"          # flat → tilted → finished
        self.rise_total = 0.0
        self._flat_rise = 0.0        # 最後に平らだったときの高さ
        self._start = self._end = 0.0
        self._since = None           # 傾き始めた / 平らになり始めた時刻
        self._flat_dist = 0.0
        self._rough_sum, self._rough_n, self._last_pitch = 0.0, 0, None
        self._smooth, self._last_t = 0.0, None

    def update(self, ds, pitch, t):
        c = self.c
        self.rise_total += ds * math.sin(pitch)
        dt = 0.0 if self._last_t is None else t - self._last_t
        self._last_t = t
        self._smooth += (pitch - self._smooth) * min(1.0, dt / (c.tilt_filter_s + dt) if dt else 0.0)
        a = abs(self._smooth)
        if self.state == "flat":
            if a < c.tilt_exit:
                self._flat_rise = self.rise_total
            if a < c.tilt_enter:
                self._since = None
            elif self._since is None:
                self._since = t
            elif t - self._since >= c.tilt_enter_s:
                self.state = "tilted"
                self._start = self._flat_rise
                self._since = None
        elif self.state == "tilted":
            if a >= c.tilt_exit:
                if self._last_pitch is not None:
                    self._rough_sum += abs(pitch - self._last_pitch)
                    self._rough_n += 1
                self._last_pitch = pitch
                self._since = None
                return
            self._last_pitch = None
            if self._since is None:
                self._since, self._flat_dist, self._end = t, 0.0, self.rise_total
            self._flat_dist += abs(ds)
            if t - self._since >= c.flat_confirm_s and self._flat_dist >= c.flat_confirm_m:
                self.state = "finished"

    @property
    def entered(self):
        return self.state != "flat"

    @property
    def finished(self):
        return self.state == "finished"

    @property
    def floor_change(self):
        rise = (self._end if self.finished else self.rise_total) - self._start
        return int(math.copysign(math.floor(abs(rise) / FLOOR_H + 0.5), rise))

    @property
    def kind(self):
        rough = self._rough_sum / self._rough_n if self._rough_n else 0.0
        return "stairs" if rough > self.c.stairs_roughness else "ramp"
