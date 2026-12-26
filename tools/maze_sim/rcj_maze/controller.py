"""マス単位の行動(止まってスキャン → 壁判定 → 探索で次のマスを決める → 旋回 → 前進)。

ロボットの種類に依存しない。入力は on_odometry / on_scan / on_floor、出力は command() の (v, ω)。
実機ではモーター制御・エンコーダー・床センサーをつなぎ込めばそのまま使える。
"""
from __future__ import annotations

import math

import numpy as np

from .config import TILE, ControlConfig, LidarConfig
from .perception import Localizer, WallObs, detect_walls, wrap
from .planner import DX, DY, Knowledge, rel_dir

STATES = ("SCAN", "TURN", "DRIVE", "BACK", "DONE")


def dir_theta(d):
    return math.pi / 2 - d * math.pi / 2


class Explorer:
    def __init__(self, planner, lidar: LidarConfig, ctrl: ControlConfig, n_per_rev: int):
        self.planner = planner
        planner.reset()
        self.lidar = lidar
        self.c = ctrl
        self.n_per_rev = n_per_rev
        self.k = Knowledge()
        self.loc = Localizer(lidar)
        self.cur = (0, 0)
        self.heading = 0
        self.state = "SCAN"
        self.target = None
        self.prev = None
        self.t = 0.0
        self.stop_time = 0.0
        self.votes = {}
        self.nscans = 0
        self.wall_log = []          # (cell, {d: WallObs}) 直近の判定
        self.last_obs = {}
        self.events = []
        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self._black_seen = False
        self._odo_log = []          # (t, 走行距離) 引っかかり検出用
        self._odo_dist = 0.0
        self._odo_last = None
        self.stalls = 0
        self.move_start = 0.0

    # ---------------------------------------------------- センサー入力
    def on_odometry(self, t, odo):
        self.t = t
        self.loc.odometry(t, odo)
        if self._odo_last is not None:
            self._odo_dist += math.hypot(odo[0] - self._odo_last[0], odo[1] - self._odo_last[1])
        self._odo_last = (odo[0], odo[1])
        self._odo_log.append((t, self._odo_dist))
        while self._odo_log and self._odo_log[0][0] < t - 1.0:
            self._odo_log.pop(0)

    def _stalled(self):
        """前進を指令し続けているのに 1 秒で 5mm も進んでいない = 壁などに当たっている。"""
        if self.t - self.move_start < 1.0 or len(self._odo_log) < 2:
            return False
        return abs(self.v_cmd) > 0.03 and self._odo_log[-1][1] - self._odo_log[0][1] < 0.005

    def on_scan(self, scan):
        stopped = self.state == "SCAN" and scan.times[0] > self.stop_time + 0.05
        gain = self.c.corr_gain_stopped if stopped else self.c.corr_gain_moving
        self.loc.update_scan(scan, gain=gain)
        if stopped:
            obs = detect_walls(self.loc.last_pts, self.loc.last_sensors, self.cur, self.n_per_rev)
            for d, o in obs.items():
                v = self.votes.setdefault(d, [0, 0, 0.0])
                v[0] += o.hits
                v[1] += o.passes
                v[2] += o.expected
            self.last_obs = obs
            self.nscans += 1

    def on_floor(self, black: bool):
        self._black_seen = black

    # ---------------------------------------------------- 行動
    def command(self):
        s = self.state
        if s == "SCAN":
            self._scan_step()
        elif s == "TURN":
            self._turn_step()
        elif s == "DRIVE":
            self._drive_step()
        elif s == "BACK":
            self._back_step()
        else:
            self.v_cmd = self.w_cmd = 0.0
        return self.v_cmd, self.w_cmd

    def _set(self, state):
        self.state = state
        if state in ("DRIVE", "BACK"):
            self.move_start = self.t
        if state == "SCAN":
            self.stop_time = self.t
            self.votes = {}
            self.nscans = 0

    def _scan_step(self):
        self.v_cmd = self.w_cmd = 0.0
        if self.nscans < self.c.scan_wait:
            return
        decided = {}
        for d in range(4):
            h, p, e = self.votes.get(d, (0, 0, 0.0))
            if h >= max(4, 0.3 * e) and h >= 3 * p:
                decided[d] = True
            elif p >= max(4, 0.3 * e) and p >= 3 * h:
                decided[d] = False
            else:
                decided[d] = None
        if any(v is None for v in decided.values()) and self.nscans < self.c.scan_wait + 3:
            return                       # 判定できない辺があればもう少し測る
        for d, v in decided.items():
            if v is None:
                v = True                 # 最後まで分からない辺は安全側で壁にする
                self.events.append((self.t, f"{self.cur} の {'NESW'[d]} 辺を判定できず壁扱い"))
            self.k.set_wall(self.cur, d, v)
        self.k.visit(self.cur)
        self.wall_log.append((self.cur, dict(decided)))
        nxt = self.planner.choose(self.k, self.cur, self.heading)
        if nxt is None:
            self._set("DONE")
            self.events.append((self.t, "探索終了"))
            return
        d = next(d for d in range(4) if (self.cur[0] + DX[d], self.cur[1] + DY[d]) == nxt)
        self.heading = d
        self.prev = self.cur
        self.target = nxt
        self._set("TURN")

    def _turn_step(self):
        err = wrap(dir_theta(self.heading) - self.loc.pose[2])
        if abs(err) < self.c.turn_tol:
            self.v_cmd = self.w_cmd = 0.0
            self._set("DRIVE")
            return
        self.v_cmd = 0.0
        self.w_cmd = float(np.clip(self.c.k_turn * err, -2.0, 2.0))
        if abs(self.w_cmd) < 0.25:
            self.w_cmd = math.copysign(0.25, err)

    def _track(self, goal, reverse=False):
        """goal(マス中心)へ heading 方向に沿って進む。戻り値: 残り距離。"""
        th_d = dir_theta(self.heading)
        u = np.array([math.cos(th_d), math.sin(th_d)])
        nleft = np.array([-u[1], u[0]])
        gx, gy = goal[0] * TILE, goal[1] * TILE
        rel = np.array([gx, gy]) - self.loc.pose[:2]
        e_a = float(rel @ u)                 # 前方向の残り
        e_l = float(-rel @ nleft)            # 進路から左へのずれ
        herr = wrap(th_d - self.loc.pose[2])
        sgn = -1.0 if reverse else 1.0
        dist = sgn * e_a
        v = min(0.2, math.sqrt(max(2 * 0.5 * max(dist, 0), 0)) + 0.02)
        self.v_cmd = sgn * v
        self.w_cmd = float(np.clip(self.c.k_heading * herr - sgn * self.c.k_lateral * e_l, -1.5, 1.5))
        return dist

    def _drive_step(self):
        if self._stalled():
            # 当たって進めない: 今いるマスで止まって測り直す(位置は壁から補正される)
            self.stalls += 1
            self.cur = self.loc.cell()
            self.events.append((self.t, f"進めない(衝突?)ので {self.cur} で測り直す"))
            self._odo_log.clear()
            self._set("SCAN")
            return
        if self._black_seen:
            self.k.mark_black(self.target)
            self.events.append((self.t, f"黒タイル {self.target} を検出、戻る"))
            self._set("BACK")
            self._back_step()
            return
        if self._track(self.target) < self.c.pos_tol:
            self.cur = self.target
            self.v_cmd = self.w_cmd = 0.0
            self._set("SCAN")

    def _back_step(self):
        if self._stalled():
            self.stalls += 1
            self.cur = self.loc.cell()
            self._odo_log.clear()
            self._set("SCAN")
            return
        if self._track(self.prev, reverse=True) < self.c.pos_tol:
            self.cur = self.prev
            self.v_cmd = self.w_cmd = 0.0
            self._set("SCAN")
