"""マス単位の行動(止まってスキャン → 壁判定 → 探索で次のマスを決める → 旋回 → 前進)。

ロボットの種類に依存しない。入力は on_odometry / on_scan / on_floor、出力は command() の (v, ω)。
実機ではモーター制御・エンコーダー・IMU・床センサーをつなぎ込めばそのまま使える。

障害物: 出発する前に find_passage で道筋を決める。よけるときは「斜めに進む → まっすぐ進む」の 2 区間になる。
通れなければ、そのマスを「入れない」と記録して選び直す。
坂・階段: 前進中に傾きが続いたら(SlopeTracker)、平らに戻るまで進み、上った高さと進んだ距離から階とマスを決める。
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .config import TILE, ControlConfig, LidarConfig
from .perception import Localizer, WallObs, detect_walls, find_passage, wrap
from .planner import DX, DY, Knowledge, edge_key, step
from .slope import SlopeTracker

STATES = ("SCAN", "TURN", "DRIVE", "BACK", "DONE")


def dir_theta(d):
    return math.pi / 2 - d * math.pi / 2


@dataclass
class Leg:
    """まっすぐ進む 1 区間。start から end まで、向き theta で進む(地図座標 [m])。"""
    start: np.ndarray
    end: np.ndarray
    theta: float


class Explorer:
    def __init__(self, planner, lidar: LidarConfig, ctrl: ControlConfig, n_per_rev: int):
        self.planner = planner
        planner.reset()
        self.lidar = lidar
        self.c = ctrl
        self.n_per_rev = n_per_rev
        self.k = Knowledge()
        self.loc = Localizer(lidar)
        self.cur = self.k.start     # (x, y, 階)
        self.heading = 0
        self.state = "SCAN"
        self.target = None
        self.t = 0.0
        self.stop_time = 0.0
        self.votes = {}
        self.nscans = 0
        self.scan_pts = []          # 止まってから測った点(障害物を探す用)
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
        self._stalled_at = {}       # (マス, 方向) → 進めなかった回数
        self.move_start = 0.0
        self.legs = []              # 今の移動の区間
        self.leg = 0
        self.backing = False        # 出発したマスへ後退している
        self.shift = 0.0            # 今の移動で障害物をよけている量
        self.shifts = 0             # 障害物をよけた回数
        self._ramp = False          # 急な上り坂かもしれない面へ向かっている
        self.passed = set()         # 通ったことのある辺
        self.slope = SlopeTracker(ctrl)
        self.slope_done = False

    # ---------------------------------------------------- センサー入力
    def on_odometry(self, t, odo, pitch=0.0):
        """odo: 車輪と IMU で積算した (x, y, θ)。距離は車輪が進んだ長さ(坂の上でも補正しない)。
        pitch: IMU の傾き [rad](前上がりが +)。"""
        self.t = t
        self.loc.odometry(t, odo, pitch)
        if self._odo_last is not None:
            dx, dy = odo[0] - self._odo_last[0], odo[1] - self._odo_last[1]
            self._odo_dist += math.hypot(dx, dy)
            if self.state == "DRIVE":
                self.slope.update(dx * math.cos(odo[2]) + dy * math.sin(odo[2]), pitch, t)
        self._odo_last = (odo[0], odo[1])
        self._odo_log.append((t, self._odo_dist))
        while self._odo_log and self._odo_log[0][0] < t - 1.0:
            self._odo_log.pop(0)

    def _stalled(self):
        """前進を指令し続けているのに 1 秒で 5mm も進んでいない = 壁などに当たっている。"""
        if self.t - self.move_start < 1.0 or len(self._odo_log) < 2:
            return False
        return abs(self.v_cmd) > 0.03 and self._odo_log[-1][1] - self._odo_log[0][1] < 0.005

    @property
    def on_slope(self):
        """坂・階段の上にいる(抜けたと分かるまで)。"""
        return self.state in ("DRIVE", "BACK") and self.slope.entered and not self.slope_done

    def on_scan(self, scan):
        stopped = self.state == "SCAN" and scan.times[0] > self.stop_time + 0.05
        gain = self.c.corr_gain_stopped if stopped else self.c.corr_gain_moving
        # 坂の上では横の壁しか信用できないので、進む向きの位置は車輪だけで進める
        self.loc.update_scan(scan, gain=gain, hold_axis=1 - self.heading % 2 if self.on_slope else None)
        if stopped:
            obs = detect_walls(self.loc.last_pts, self.loc.last_sensors, self.cur, self.n_per_rev)
            for d, o in obs.items():
                v = self.votes.setdefault(d, [0, 0, 0.0])
                v[0] += o.hits
                v[1] += o.passes
                v[2] += o.expected
            self.last_obs = obs
            self.scan_pts.append(self.loc.last_pts)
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
            self.scan_pts = []

    def _log(self, msg):
        self.events.append((self.t, msg))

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
                self._log(f"{self.cur} の {'NESW'[d]} 辺を判定できず壁扱い")
            self.k.set_wall(self.cur, d, v)
        self.k.visit(self.cur)
        self.wall_log.append((self.cur, dict(decided)))
        while True:
            nxt = self.planner.choose(self.k, self.cur, self.heading)
            if nxt is None:
                self._set("DONE")
                self._log("探索終了")
                return
            d = self.k.dir_to(self.cur, nxt)
            if self._plan(d):
                break
            self.k.mark_blocked(self.cur, d)
            self._log(f"障害物で {step(self.cur, d)} へ進めない")
        self.heading = d
        self.target = nxt
        self.backing = False
        self.slope.reset()
        self.slope_done = False
        self._set("TURN")

    def _plan(self, d):
        """d の隣へ進む区間 legs を決める。障害物で通れなければ False。"""
        # 一度通れた所は、測るたびの誤差で「通れない」に変わらないよう余裕を小さくする
        margin = self.c.obstacle_margin * (0.5 if edge_key(self.cur, d) in self.passed else 1.0)
        ps = find_passage(np.vstack(self.scan_pts), self.loc.pose, self.cur, d, self.c, margin, len(self.scan_pts))
        if ps is None:
            return False
        center = np.array(self.cur[:2], float) * TILE
        u, r = np.array([DX[d], DY[d]], float), np.array([DY[d], -DX[d]], float)
        path = list(ps.path)
        known = self.k.slopes.get((self.cur, d))
        if known:
            path[-1] = ((known.tiles + 1) * TILE, path[-1][1])
        if len(path) == 2 and ps.shift == 0.0 and abs(path[0][0]) < 0.02:
            path[0] = (0.0, 0.0)         # よけた後でなければ、マスの中心同士を結ぶ線の上を進む
        P = [center + a * u + b * r for a, b in path]
        self.legs = [Leg(p, q, math.atan2(*(q - p)[::-1])) for p, q in zip(P[:-1], P[1:])]
        self.legs[-1].theta = dir_theta(d)
        self.leg = 0
        self.shift = ps.shift
        self._ramp = ps.ramp
        if ps.shift:
            self.shifts += 1
            self._log(f"障害物をよけて {'右' if ps.shift > 0 else '左'}へ {abs(ps.shift) * 1000:.0f}mm ずれる")
        return True

    def _turn_step(self):
        err = wrap(self.legs[self.leg].theta - self.loc.pose[2])
        if abs(err) < self.c.turn_tol:
            self.v_cmd = self.w_cmd = 0.0
            self._set("BACK" if self.backing else "DRIVE")
            return
        self.v_cmd = 0.0
        self.w_cmd = float(np.clip(self.c.k_turn * err, -2.0, 2.0))
        if abs(self.w_cmd) < 0.25:
            self.w_cmd = math.copysign(0.25, err)

    def _track(self, goal, theta, reverse=False):
        """goal へ、向き theta の線に沿って進む。戻り値: 残り距離。"""
        u = np.array([math.cos(theta), math.sin(theta)])
        nleft = np.array([-u[1], u[0]])
        rel = goal - self.loc.pose[:2]
        e_a = float(rel @ u)                 # 前方向の残り
        e_l = float(-rel @ nleft)            # 進路から左へのずれ
        herr = wrap(theta - self.loc.pose[2])
        sgn = -1.0 if reverse else 1.0
        dist = sgn * e_a
        v_max = self.c.v_slope if self.on_slope else 0.2
        v = min(v_max, math.sqrt(max(2 * 0.5 * max(dist, 0), 0)) + 0.02)
        self.v_cmd = sgn * v
        self.w_cmd = float(np.clip(self.c.k_heading * herr - sgn * self.c.k_lateral * e_l, -1.5, 1.5))
        return dist

    def _along(self):
        """出発したマスの中心から進んだ距離。"""
        d = self.heading
        return float((self.loc.pose[:2] - np.array(self.cur[:2]) * TILE) @ np.array([DX[d], DY[d]], float))

    def _go_back(self):
        """来た区間を後退で戻る。"""
        self.backing = True
        self._set("BACK")
        self._back_step()

    def _drive_step(self):
        leg = self.legs[self.leg]
        key = (self.cur, self.heading)
        if self._stalled():
            self.stalls += 1
            self._odo_log.clear()
            self._stalled_at[key] = self._stalled_at.get(key, 0) + 1
            if self.slope.entered or self._stalled_at[key] >= 2:
                # 坂の途中や、同じ所で 2 回目: 見えていない物でふさがっているとみなして戻る
                self.k.mark_blocked(*key)
                self._log(f"{step(*key)} へ進めないので戻る")
                self._go_back()
                return
            # 当たって進めない: 今いるマスで止まって測り直す(位置は壁から補正される)
            self.cur = (*self.loc.cell(), self.cur[2])
            self._log(f"進めない(衝突?)ので {self.cur} で測り直す")
            self._set("SCAN")
            return
        if self.on_slope:
            if not self.slope.finished:
                # 平らになるまで、線の上の 1m 先を目標に進み続ける
                u = np.array([math.cos(leg.theta), math.sin(leg.theta)])
                self._track(leg.start + (float((self.loc.pose[:2] - leg.start) @ u) + 1.0) * u, leg.theta)
                return
            self._leave_slope(leg)
        if self._black_seen and not self.slope.entered:
            self.k.mark_black(self.target)
            self._log(f"黒タイル {self.target} を検出、戻る")
            self._go_back()
            return
        if self._ramp and not self.slope.entered and self._along() > 0.2:
            self._ramp = False
            if not self._something_ahead():
                return                   # 遠くの壁を見まちがえただけだった
            self.k.mark_blocked(*key)
            self._log(f"坂ではなく障害物だったので {step(*key)} から戻る")
            self._go_back()
            return
        if self._track(leg.end, leg.theta) >= self.c.pos_tol:
            return
        self.v_cmd = self.w_cmd = 0.0
        if self.leg + 1 < len(self.legs):
            self.leg += 1
            self._set("TURN")
            return
        self._arrive()

    def _something_ahead(self):
        """今の点群で、目標のマスの中心までに障害物があるか。"""
        ps = find_passage(self.loc.last_pts, self.loc.pose, self.cur, self.heading, self.c, 0.0)
        return ps is None or ps.ramp or ps.shift != 0.0

    def _leave_slope(self, leg):
        """坂を抜けた: 進んだ距離から何マス先に着くかを決めて、そのマスの中心を目標にする。"""
        self.slope_done = True
        known = self.k.slopes.get((self.cur, self.heading))
        n = known.tiles + 1 if known else max(2, int(round((self._along() + self.c.slope_lookahead) / TILE)))
        u = np.array([DX[self.heading], DY[self.heading]], float)
        off = leg.end - np.array(self.cur[:2]) * TILE
        leg.end = leg.end + u * (n * TILE - float(off @ u))
        self._slope_tiles = n - 1

    def _arrive(self):
        key = (self.cur, self.heading)
        self.passed.add(edge_key(*key))
        if self.slope_done and key not in self.k.slopes:
            df = self.slope.floor_change
            if df == 0:                  # 階の変わらない段差
                self.cur = (*self.loc.cell(), self.cur[2])
            else:
                self.cur = self.k.add_slope(*key, df, self._slope_tiles, self.slope.kind)
                name = "階段" if self.slope.kind == "stairs" else "坂"
                self._log(f"{self._slope_tiles} マスの{name}を{'上' if df > 0 else '下'}って {self.cur[2]:+d} 階へ")
        else:
            self.cur = self.target
        self.passed.add(edge_key(self.cur, (self.heading + 2) % 4))
        self._set("SCAN")

    def _back_step(self):
        leg = self.legs[self.leg]
        if self._stalled():
            self.stalls += 1
            self.cur = (*self.loc.cell(), self.cur[2])
            self._odo_log.clear()
            self._set("SCAN")
            return
        if self._track(leg.start, leg.theta, reverse=True) < self.c.pos_tol:
            self.v_cmd = self.w_cmd = 0.0
            if self.leg > 0:
                self.leg -= 1
                self._set("TURN")
            else:
                self._set("SCAN")
