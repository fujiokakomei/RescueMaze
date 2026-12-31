"""迷路の正解データ(シミュレーター側だけが知っている)。

座標: セル (x, y, f)。x は東向き、y は北向き、f は階(一番下が 0)。1階だけなら (x, y) と書いてよい。
セル (x, y) の中心はワールド座標 ((x+0.5)*TILE, (y+0.5)*TILE)。どの階も同じ大きさで、真上に重なる。
方角: 0=北(+y) 1=東(+x) 2=南 3=西。

階と階は坂・階段(Slope)でつながる。坂のタイルは、つながっている両方の階で "slope" になり、
坂の入口・出口からしか出入りできない(mapping/src/MazeSimulator.hpp の SlopeSpec と同じ)。
"""
from __future__ import annotations

import json
import math
import random
from collections import deque
from dataclasses import asdict, dataclass

import numpy as np

from .config import TILE, WALL_T, ControlConfig

DX = (0, 1, 0, -1)
DY = (1, 0, -1, 0)
DIR_NAMES = "NESW"
TILE_TYPES = ("normal", "black", "swamp", "checkpoint", "slope")
MAX_SLOPE_TILES = 3      # これより長いと傾きが 8° を下回り、坂だと分からない


def dir_to_theta(d: int) -> float:
    """方角 → 数学角(東=0, 反時計回り+)。"""
    return math.pi / 2 - d * math.pi / 2


def theta_to_dir(theta: float) -> int:
    return int(round((math.pi / 2 - theta) / (math.pi / 2))) % 4


def shift_candidates(limit, step=0.004):
    """障害物をよけるときの横ずらし量の候補。小さい順に 0, +, -, ... (右が +)。"""
    out = [0.0]
    for k in range(1, int(limit / step + 1e-6) + 1):
        out += [k * step, -k * step]
    return out


@dataclass
class Obstacle:
    """床に置いた障害物。(x, y) は中心のワールド座標 [m]。round なら直径 w の円柱、でなければ w x h の箱。"""
    x: float
    y: float
    w: float
    h: float
    round: bool = False

    @property
    def box(self):
        return (self.x - self.w / 2, self.y - self.h / 2, self.x + self.w / 2, self.y + self.h / 2)

    def distance(self, x0, y0, x1=None, y1=None):
        """点 (x0, y0)、または縦か横の線分 (x0, y0)-(x1, y1) までの距離。"""
        x1, y1 = (x0 if x1 is None else x1), (y0 if y1 is None else y1)
        b = (self.x, self.y, self.x, self.y) if self.round else self.box
        dx = max(b[0] - max(x0, x1), min(x0, x1) - b[2], 0.0)
        dy = max(b[1] - max(y0, y1), min(y0, y1) - b[3], 0.0)
        return math.hypot(dx, dy) - (self.w / 2 if self.round else 0.0)


@dataclass(frozen=True)
class Slope:
    """坂・階段。floor 階のセル (x, y) から dir へ tiles 枚上って、floor+1 階に着く。"""
    x: int
    y: int
    floor: int
    dir: int
    tiles: int = 2
    kind: str = "ramp"       # "ramp" / "stairs"

    @property
    def length(self):
        return self.tiles * TILE

    @property
    def entry(self):
        """下の階側の、坂の手前のセル。"""
        return (self.x - DX[self.dir], self.y - DY[self.dir], self.floor)

    @property
    def exit(self):
        """上の階側の、坂を上りきった先のセル。"""
        return (self.x + DX[self.dir] * self.tiles, self.y + DY[self.dir] * self.tiles, self.floor + 1)

    @property
    def tiles_xy(self):
        return [(self.x + DX[self.dir] * i, self.y + DY[self.dir] * i) for i in range(self.tiles)]

    @property
    def cells(self):
        """坂のタイル(両方の階)。"""
        return [(x, y, f) for f in (self.floor, self.floor + 1) for x, y in self.tiles_xy]

    def along(self, px, py):
        """坂の下の端から上る向きに測った距離 [m]。0〜length が坂の上。"""
        cx, cy = Maze.cell_center(self.x, self.y)
        return (px - cx) * DX[self.dir] + (py - cy) * DY[self.dir] + TILE / 2


class Floor:
    """1階分の壁・タイル・障害物。"""

    def __init__(self, w, h, hwalls=None, vwalls=None, tiles=None, obstacles=None):
        # hwalls (h+1, w): y=j の横壁 (セル (i, j-1) と (i, j) の間)
        # vwalls (h, w+1): x=i の縦壁 (セル (i-1, j) と (i, j) の間)
        self.hwalls = np.zeros((h + 1, w), dtype=bool) if hwalls is None else np.array(hwalls, dtype=bool)
        self.vwalls = np.zeros((h, w + 1), dtype=bool) if vwalls is None else np.array(vwalls, dtype=bool)
        self.tiles = [["normal"] * w for _ in range(h)] if tiles is None else [list(r) for r in tiles]
        self.obstacles: list[Obstacle] = list(obstacles or [])

    def to_dict(self):
        return dict(hwalls=self.hwalls.astype(int).tolist(), vwalls=self.vwalls.astype(int).tolist(),
                    tiles=self.tiles, obstacles=[asdict(o) for o in self.obstacles])


class Maze:
    def __init__(self, w, h, hwalls=None, vwalls=None, tiles=None, start=(0, 0), start_dir=0, name="",
                 floors=None, slopes=()):
        self.w, self.h = w, h
        self.floors: list[Floor] = floors or [Floor(w, h, hwalls, vwalls, tiles)]
        self.slopes: list[Slope] = []
        self._slope_cells = {}
        self.start = start
        self.start_dir = start_dir
        self.name = name
        self.close_border()
        for s in slopes:
            self.add_slope(s)

    # 1階だけの迷路として扱うとき用
    hwalls = property(lambda self: self.floors[0].hwalls)
    vwalls = property(lambda self: self.floors[0].vwalls)
    tiles = property(lambda self: self.floors[0].tiles)

    @property
    def start(self):
        return self._start

    @start.setter
    def start(self, c):
        self._start = (c[0], c[1], c[2] if len(c) > 2 else 0)

    # ---- 基本操作 ----
    def close_border(self):
        """外周の壁と、坂の横・裏側の壁を必ず立て、坂の入口・出口を必ず開ける。"""
        for fl in self.floors:
            fl.hwalls[0, :] = fl.hwalls[self.h, :] = True
            fl.vwalls[:, 0] = fl.vwalls[:, self.w] = True
        for s in self.slopes:
            for x, y, f in s.cells:
                for d in range(4):
                    if d % 2 != s.dir % 2:
                        self._put(x, y, d, f, True)
            (x0, y0), (x1, y1) = s.tiles_xy[0], s.tiles_xy[-1]
            back = (s.dir + 2) % 4
            self._put(x0, y0, back, s.floor, False)       # 下の階: 入口は開き、奥は坂の下でふさがる
            self._put(x1, y1, s.dir, s.floor, True)
            self._put(x0, y0, back, s.floor + 1, True)    # 上の階: 出口は開き、手前は吹き抜けの端の壁
            self._put(x1, y1, s.dir, s.floor + 1, False)
            for x, y, f in s.cells:
                if (x, y) != (x1, y1):
                    self._put(x, y, s.dir, f, False)

    def inside(self, x, y, f=0):
        return 0 <= x < self.w and 0 <= y < self.h and 0 <= f < len(self.floors)

    def has_wall(self, x, y, d, f=0) -> bool:
        fl = self.floors[f]
        if d == 0:
            return bool(fl.hwalls[y + 1, x])
        if d == 2:
            return bool(fl.hwalls[y, x])
        if d == 1:
            return bool(fl.vwalls[y, x + 1])
        return bool(fl.vwalls[y, x])

    def _put(self, x, y, d, f, val):
        fl = self.floors[f]
        if d == 0:
            fl.hwalls[y + 1, x] = val
        elif d == 2:
            fl.hwalls[y, x] = val
        elif d == 1:
            fl.vwalls[y, x + 1] = val
        else:
            fl.vwalls[y, x] = val

    def set_wall(self, x, y, d, val: bool, f=0):
        self._put(x, y, d, f, val)
        self.close_border()

    def tile(self, x, y, f=0):
        return self.floors[f].tiles[y][x]

    def set_tile(self, x, y, t, f=0):
        self.floors[f].tiles[y][x] = t

    # ---- 階と坂 ----
    def add_floor(self):
        self.floors.append(Floor(self.w, self.h))
        self.close_border()

    def remove_top_floor(self):
        """一番上の階を、そこへつながる坂ごと消す。"""
        top = len(self.floors) - 1
        if top == 0:
            return
        for s in [s for s in self.slopes if s.floor + 1 == top]:
            self.remove_slope(s)
        self.floors.pop()
        if self.start[2] == top:
            self.start = next(((x, y, f) for f in range(top) for y in range(self.h) for x in range(self.w)
                               if self.tile(x, y, f) != "slope"), (0, 0, 0))

    def slope_at(self, x, y, f):
        return self._slope_cells.get((x, y, f))

    def slope_ends(self):
        return {c for s in self.slopes for c in (s.entry, s.exit)}

    def slope_problem(self, s: Slope):
        """坂 s を置けない理由。置けるなら None。"""
        if not 1 <= s.tiles <= MAX_SLOPE_TILES:
            return f"坂の長さは 1〜{MAX_SLOPE_TILES} マスです"
        if s.floor + 1 >= len(self.floors):
            return "上の階がありません(先に階を追加してください)"
        ends = (s.entry, s.exit)
        if not all(self.inside(*c) for c in [*s.cells, *ends]):
            return "坂か、その前後のマスが迷路からはみ出します"
        if self.start in s.cells:
            return "スタートのマスには置けません"
        if any(c in self._slope_cells for c in [*s.cells, *ends]) or self.slope_ends() & set(s.cells):
            return "ほかの坂と重なるか、坂の出入口をふさぎます"
        return None

    def add_slope(self, s: Slope):
        why = self.slope_problem(s)
        if why:
            raise ValueError(why)
        self.slopes.append(s)
        for x, y, f in s.cells:
            self._slope_cells[(x, y, f)] = s
            self.set_tile(x, y, "slope", f)
            fl = self.floors[f]
            cx, cy = self.cell_center(x, y)
            fl.obstacles = [o for o in fl.obstacles if max(abs(o.x - cx), abs(o.y - cy)) >= TILE / 2]
        for x, y, f in (s.entry, s.exit):
            if self.tile(x, y, f) == "black":
                self.set_tile(x, y, "normal", f)
        self.close_border()

    def remove_slope(self, s: Slope):
        """坂を消す。坂だったマスは壁で囲まれたまま残る。"""
        self.slopes.remove(s)
        for x, y, f in s.cells:
            del self._slope_cells[(x, y, f)]
            self.set_tile(x, y, "normal", f)

    # ---- 移動できるか ----
    def move(self, c, d):
        """セル c から d へ進んで着くセルと、通る坂(なければ None)。壁や障害物は見ない。"""
        x, y, f = c
        n = (x + DX[d], y + DY[d], f)
        s = self.slope_at(*n)
        if s is not None and c == s.entry and d == s.dir:
            return s.exit, s
        if s is not None and c == s.exit and d == (s.dir + 2) % 4:
            return s.entry, s
        return n, None

    def passage(self, c, d, need=None):
        """セル c から隣のマスへ、障害物をよけて進めるか。
        中心線からの横ずらし量 [m](進む向きの右が +)を返す。通れなければ None。"""
        x, y, f = c
        obs = self.floors[f].obstacles
        if not obs:
            return 0.0
        cc = ControlConfig()
        need = cc.robot_radius + cc.obstacle_margin if need is None else need
        cx, cy = self.cell_center(x, y)
        near = [o for o in obs if o.distance(cx, cy, cx + DX[d] * TILE, cy + DY[d] * TILE) < need + cc.max_shift]
        for s in shift_candidates(cc.max_shift):
            sx, sy = cx + s * DY[d], cy - s * DX[d]
            if all(o.distance(sx, sy, sx + DX[d] * TILE, sy + DY[d] * TILE) >= need for o in near):
                return s
        return None

    def neighbors(self, x, y, f=0, skip_black=True):
        for d in range(4):
            if self.has_wall(x, y, d, f):
                continue
            n, _ = self.move((x, y, f), d)
            if not self.inside(*n) or (skip_black and self.tile(*n) == "black"):
                continue
            if self.passage((x, y, f), d) is not None:
                yield d, n

    def reachable(self, skip_black=True):
        seen = {self.start}
        q = deque([self.start])
        while q:
            c = q.popleft()
            for _, n in self.neighbors(*c, skip_black=skip_black):
                if n not in seen:
                    seen.add(n)
                    q.append(n)
        return seen

    @staticmethod
    def cell_center(x, y, f=0):
        return ((x + 0.5) * TILE, (y + 0.5) * TILE)

    # ---- 描画・レイキャスト用の線分 ----
    def wall_segments(self, f=0):
        """f 階の壁の中心線 [(x0, y0, x1, y1), ...]。"""
        fl = self.floors[f]
        segs = []
        for j in range(self.h + 1):
            for i in range(self.w):
                if fl.hwalls[j, i]:
                    segs.append((i * TILE, j * TILE, (i + 1) * TILE, j * TILE))
        for j in range(self.h):
            for i in range(self.w + 1):
                if fl.vwalls[j, i]:
                    segs.append((i * TILE, j * TILE, i * TILE, (j + 1) * TILE))
        return segs

    def wall_boxes(self, f=0):
        """厚みのある壁の矩形 (xmin, ymin, xmax, ymax) の配列。"""
        t = WALL_T / 2
        boxes = []
        for x0, y0, x1, y1 in self.wall_segments(f):
            boxes.append((min(x0, x1) - t, min(y0, y1) - t, max(x0, x1) + t, max(y0, y1) + t))
        return np.array(boxes, dtype=float).reshape(-1, 4)

    # ---- 保存・読み込み ----
    def to_dict(self):
        return dict(w=self.w, h=self.h, name=self.name, floors=[fl.to_dict() for fl in self.floors],
                    slopes=[asdict(s) for s in self.slopes], start=list(self.start), start_dir=self.start_dir)

    @classmethod
    def from_dict(cls, d):
        # 階が無かった頃の JSON は、hwalls などが一番上の階層にある
        floors = [Floor(d["w"], d["h"], fl["hwalls"], fl["vwalls"], fl["tiles"],
                        [Obstacle(**o) for o in fl.get("obstacles", [])]) for fl in d.get("floors", [d])]
        return cls(d["w"], d["h"], start=tuple(d["start"]), start_dir=d.get("start_dir", 0), name=d.get("name", ""),
                   floors=floors, slopes=[Slope(**s) for s in d.get("slopes", [])])

    def save(self, path):
        with open(path, "w", encoding="utf-8") as f:
            json.dump(self.to_dict(), f, ensure_ascii=False)

    @classmethod
    def load(cls, path):
        with open(path, encoding="utf-8") as f:
            return cls.from_dict(json.load(f))

    def copy(self):
        return Maze.from_dict(self.to_dict())


# ---------------------------------------------------------------- 生成
def generate(w, h, loops=0.15, black=0.03, swamp=0.0, seed=None, floors=1, obstacles=0.0) -> Maze:
    """穴掘り法で迷路を作り、壁を一部抜いてループ(フローティングウォール)を作る。

    loops: 抜く内壁の割合。black: 黒タイルの割合(全ての通常マスに到達できるものだけ採用)。
    floors: 階の数(2 以上なら 2〜3 マスの坂・階段でつなぐ)。obstacles: 障害物を置くマスの割合。
    """
    rng = random.Random(seed)
    m = Maze(w, h, floors=[Floor(w, h) for _ in range(floors)])
    for fl in m.floors:
        fl.hwalls[:, :] = True
        fl.vwalls[:, :] = True
    m.start = (rng.randrange(w), 0) if h > 1 else (0, 0)
    if floors > 1:
        m.start = (*m.start[:2], rng.randrange(floors))
        _place_slopes(m, rng)
    ends = m.slope_ends()

    def free(x, y, f):
        return m.inside(x, y, f) and m.slope_at(x, y, f) is None

    for f in range(floors):
        root = m.start if f == m.start[2] else min(c for c in ends if c[2] == f)
        stack = [root]
        seen = {root}
        while stack:
            x, y, _ = stack[-1]
            opts = [d for d in range(4) if free(x + DX[d], y + DY[d], f) and (x + DX[d], y + DY[d], f) not in seen]
            if not opts:
                stack.pop()
                continue
            d = rng.choice(opts)
            m.set_wall(x, y, d, False, f)
            n = (x + DX[d], y + DY[d], f)
            seen.add(n)
            stack.append(n)
        inner = [(x, y, d) for y in range(h) for x in range(w) for d in (0, 1)
                 if free(x, y, f) and free(x + DX[d], y + DY[d], f) and m.has_wall(x, y, d, f)]
        rng.shuffle(inner)
        for x, y, d in inner[: int(len(inner) * loops)]:
            m.set_wall(x, y, d, False, f)
    cells = [(x, y, f) for f in range(floors) for y in range(h) for x in range(w)
             if (x, y, f) != m.start and free(x, y, f) and (x, y, f) not in ends]
    rng.shuffle(cells)
    total = w * h * floors
    left = len(m.reachable())
    want = int(total * black)
    for c in cells:
        if want <= 0:
            break
        m.set_tile(*c[:2], "black", c[2])
        if len(m.reachable()) != left - 1:
            m.set_tile(*c[:2], "normal", c[2])
        else:
            left -= 1
            want -= 1
    for c in cells:
        if m.tile(*c) == "normal" and rng.random() < swamp:
            m.set_tile(*c[:2], "swamp", c[2])
    if obstacles > 0:
        _place_obstacles(m, rng, [c for c in cells if m.tile(*c) == "normal"], int(round(total * obstacles)))
    m.start_dir = 0
    m.name = f"random {w}x{h} seed={seed}" + (f" {floors}階" if floors > 1 else "")
    return m


def _place_slopes(m, rng):
    """となり合う階を坂・階段で 1 本(ときどき 2 本)ずつつなぐ。"""
    def connected(f):
        cells = {(x, y) for y in range(m.h) for x in range(m.w) if m.slope_at(x, y, f) is None}
        seen = {min(cells)}
        q = deque(seen)
        while q:
            x, y = q.popleft()
            for d in range(4):
                n = (x + DX[d], y + DY[d])
                if n in cells and n not in seen:
                    seen.add(n)
                    q.append(n)
        return len(seen) == len(cells)

    for f in range(len(m.floors) - 1):
        for k in range(2 if rng.random() < 0.3 else 1):
            for attempt in range(600):
                tiles = rng.choice((2, 3)) if attempt < 400 else 1      # 狭い迷路では短い坂にする
                s = Slope(rng.randrange(m.w), rng.randrange(m.h), f, rng.randrange(4), tiles,
                          rng.choice(("ramp", "stairs")))
                if m.slope_problem(s):
                    continue
                m.add_slope(s)
                if connected(f) and connected(f + 1):
                    break
                m.remove_slope(s)
                for x, y, g in s.cells:
                    for d in range(4):
                        m.set_wall(x, y, d, True, g)
            else:
                if k == 0:
                    raise ValueError("迷路が小さすぎて坂を置けません")


def _place_obstacles(m, rng, cells, want):
    """障害物を want 個置く。よけて通れるものと、通れずマスごとふさぐものを交互に作る。

    よける側は少し広め、ふさぐ側は明らかに通れない寸法だけを使い、どちらとも言えない置き方はしない。"""
    r = ControlConfig().robot_radius
    cells = [c for c in cells if m.inside(*c)]
    blocking = False
    for c in cells:
        if want <= 0:
            return
        fl = m.floors[c[2]]
        before = m.reachable()
        cx, cy = m.cell_center(c[0], c[1])
        for _ in range(12):
            rnd = rng.random() < 0.4
            if blocking:
                w = rng.uniform(0.09, 0.14)
                o = Obstacle(cx + rng.uniform(-0.015, 0.015), cy + rng.uniform(-0.015, 0.015), w,
                             w if rnd else rng.uniform(0.09, 0.14), rnd)
            else:
                w = rng.uniform(0.045, 0.075)
                h = w if rnd else rng.uniform(0.045, 0.075)
                gx, gy = (TILE - WALL_T - w) / 2 - rng.uniform(0, 0.005), (TILE - WALL_T - h) / 2 - rng.uniform(0, 0.005)
                o = Obstacle(cx + rng.choice((-1, 1)) * gx, cy + rng.choice((-1, 1)) * gy, w, h, rnd)
            fl.obstacles.append(o)
            sides = [(c, d) for d in range(4) if not m.has_wall(*c[:2], d, c[2])]
            if blocking:
                good = m.reachable() == before - {c} and all(m.passage(c, d, r + 0.003) is None for _, d in sides)
            else:
                good = all(m.passage(c, d, r + 0.025) is not None for _, d in sides) and m.reachable() == before
            if good:
                want -= 1
                blocking = not blocking
                break
            fl.obstacles.pop()


def _from_ascii(rows, name):
    """テキストから1階分の迷路を作る。'+'角 '-'/'|'壁 'S'スタート 'B'黒 'W'沼 'C'チェックポイント。
    セル1つ = 横3文字 + 区切り、縦1行。上の行が北。"""
    h = (len(rows) - 1) // 2
    w = (len(rows[0]) - 1) // 4
    m = Maze(w, h, name=name)
    for r in range(h + 1):
        line = rows[2 * r]
        for i in range(w):
            m.hwalls[h - r, i] = line[4 * i + 2] == "-"
    for r in range(h):
        line = rows[2 * r + 1]
        y = h - 1 - r
        for i in range(w + 1):
            m.vwalls[y, i] = line[4 * i] == "|"
        for i in range(w):
            ch = line[4 * i + 2]
            if ch == "S":
                m.start = (i, y)
            elif ch in "BWC":
                m.tiles[y][i] = {"B": "black", "W": "swamp", "C": "checkpoint"}[ch]
    m.close_border()
    return m


PRESETS = {
    "例: 行き止まりの枝": [
        "+---+---+---+---+---+---+",
        "|           |           |",
        "+   +---+   +   +---+   +",
        "|   |       |   |       |",
        "+   +   +---+   +   +---+",
        "|   |           |       |",
        "+   +---+---+   +---+   +",
        "| S                     |",
        "+---+---+---+---+---+---+",
    ],
    "例: フローティングウォール": [
        "+---+---+---+---+---+---+---+",
        "|                           |",
        "+   +---+---+   +---+---+   +",
        "|   |       |   |       |   |",
        "+   +   +   +   +   +   +   +",
        "|       |               |   |",
        "+   +---+---+   +---+---+   +",
        "|                           |",
        "+   +---+   +---+   +---+   +",
        "| S |                       |",
        "+---+---+---+---+---+---+---+",
    ],
    "例: 黒タイルと沼": [
        "+---+---+---+---+---+",
        "|       |           |",
        "+   +   +   +---+   +",
        "|   | B     | W     |",
        "+   +---+   +   +   +",
        "|       |       | C |",
        "+---+   +---+   +   +",
        "| S                 |",
        "+---+---+---+---+---+",
    ],
    "例: 2階建てと障害物": dict(
        floors=[[
            "+---+---+---+---+---+",
            "|                   |",
            "+   +---+---+---+   +",
            "|           |       |",
            "+   +---+   +   +---+",
            "|   |           |   |",
            "+   +   +---+   +   +",
            "| S                 |",
            "+---+---+---+---+---+",
        ], [
            "+---+---+---+---+---+",
            "|   |       |       |",
            "+   +---+---+---+   +",
            "|                   |",
            "+   +---+   +---+   +",
            "|   | B     |       |",
            "+   +---+   +   +---+",
            "|                   |",
            "+---+---+---+---+---+",
        ]],
        # 下の階の左上から東へ 2 マス上って、上の階の (3, 3) に着く
        slopes=[Slope(1, 3, 0, 1, 2, "ramp")],
        # (階, x, y, 幅, 奥行き, 円柱か)。x, y はマス単位
        obstacles=[(0, 1.80, 0.17, 0.06, 0.05, False),     # 左(北)へよければ通れる
                   (0, 4.50, 0.50, 0.12, 0.10, False),     # マスをふさぐ
                   (1, 0.15, 1.20, 0.06, 0.06, True),      # 右へよければ通れる
                   (1, 3.50, 1.50, 0.11, 0.11, True)]),    # マスをふさぐ
}


def preset(name) -> Maze:
    p = PRESETS[name]
    if isinstance(p, list):
        return _from_ascii(p, name)
    parts = [_from_ascii(rows, name) for rows in p["floors"]]
    m = Maze(parts[0].w, parts[0].h, start=parts[0].start, name=name, floors=[q.floors[0] for q in parts],
             slopes=p["slopes"])
    for f, x, y, w, h, rnd in p["obstacles"]:
        m.floors[f].obstacles.append(Obstacle(x * TILE, y * TILE, w, h, rnd))
    return m
