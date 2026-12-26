"""迷路の正解データ(シミュレーター側だけが知っている)。

座標: セル (x, y)。x は東向き、y は北向き。セル (x, y) の中心はワールド座標
((x+0.5)*TILE, (y+0.5)*TILE)。
方角: 0=北(+y) 1=東(+x) 2=南 3=西。
"""
from __future__ import annotations

import json
import math
import random
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .config import TILE, WALL_T

DX = (0, 1, 0, -1)
DY = (1, 0, -1, 0)
DIR_NAMES = "NESW"
TILE_TYPES = ("normal", "black", "swamp", "checkpoint")


def dir_to_theta(d: int) -> float:
    """方角 → 数学角(東=0, 反時計回り+)。"""
    return math.pi / 2 - d * math.pi / 2


def theta_to_dir(theta: float) -> int:
    return int(round((math.pi / 2 - theta) / (math.pi / 2))) % 4


@dataclass
class Maze:
    w: int
    h: int
    hwalls: np.ndarray = None   # (h+1, w): y=j の横壁 (セル (i, j-1) と (i, j) の間)
    vwalls: np.ndarray = None   # (h, w+1): x=i の縦壁 (セル (i-1, j) と (i, j) の間)
    tiles: list = None          # tiles[y][x] = TILE_TYPES の1つ
    start: tuple = (0, 0)
    start_dir: int = 0
    name: str = ""

    def __post_init__(self):
        if self.hwalls is None:
            self.hwalls = np.zeros((self.h + 1, self.w), dtype=bool)
        if self.vwalls is None:
            self.vwalls = np.zeros((self.h, self.w + 1), dtype=bool)
        if self.tiles is None:
            self.tiles = [["normal"] * self.w for _ in range(self.h)]
        self.close_border()

    # ---- 基本操作 ----
    def close_border(self):
        self.hwalls[0, :] = self.hwalls[self.h, :] = True
        self.vwalls[:, 0] = self.vwalls[:, self.w] = True

    def inside(self, x, y):
        return 0 <= x < self.w and 0 <= y < self.h

    def has_wall(self, x, y, d) -> bool:
        if d == 0:
            return bool(self.hwalls[y + 1, x])
        if d == 2:
            return bool(self.hwalls[y, x])
        if d == 1:
            return bool(self.vwalls[y, x + 1])
        return bool(self.vwalls[y, x])

    def set_wall(self, x, y, d, val: bool):
        if d == 0:
            self.hwalls[y + 1, x] = val
        elif d == 2:
            self.hwalls[y, x] = val
        elif d == 1:
            self.vwalls[y, x + 1] = val
        else:
            self.vwalls[y, x] = val
        self.close_border()

    def tile(self, x, y):
        return self.tiles[y][x]

    def neighbors(self, x, y, skip_black=True):
        for d in range(4):
            if self.has_wall(x, y, d):
                continue
            nx, ny = x + DX[d], y + DY[d]
            if self.inside(nx, ny) and not (skip_black and self.tile(nx, ny) == "black"):
                yield d, (nx, ny)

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
    def cell_center(x, y):
        return ((x + 0.5) * TILE, (y + 0.5) * TILE)

    # ---- 描画・レイキャスト用の線分 ----
    def wall_segments(self):
        """壁の中心線 [(x0, y0, x1, y1), ...]。"""
        segs = []
        for j in range(self.h + 1):
            for i in range(self.w):
                if self.hwalls[j, i]:
                    segs.append((i * TILE, j * TILE, (i + 1) * TILE, j * TILE))
        for j in range(self.h):
            for i in range(self.w + 1):
                if self.vwalls[j, i]:
                    segs.append((i * TILE, j * TILE, i * TILE, (j + 1) * TILE))
        return segs

    def wall_boxes(self):
        """厚みのある壁の矩形 (xmin, ymin, xmax, ymax) の配列。"""
        t = WALL_T / 2
        boxes = []
        for x0, y0, x1, y1 in self.wall_segments():
            boxes.append((min(x0, x1) - t, min(y0, y1) - t, max(x0, x1) + t, max(y0, y1) + t))
        return np.array(boxes, dtype=float).reshape(-1, 4)

    # ---- 保存・読み込み ----
    def to_dict(self):
        return dict(w=self.w, h=self.h, name=self.name,
                    hwalls=self.hwalls.astype(int).tolist(), vwalls=self.vwalls.astype(int).tolist(),
                    tiles=self.tiles, start=list(self.start), start_dir=self.start_dir)

    @classmethod
    def from_dict(cls, d):
        m = cls(d["w"], d["h"], np.array(d["hwalls"], dtype=bool), np.array(d["vwalls"], dtype=bool),
                [list(r) for r in d["tiles"]], tuple(d["start"]), d.get("start_dir", 0), d.get("name", ""))
        return m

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
def generate(w, h, loops=0.15, black=0.03, swamp=0.0, seed=None) -> Maze:
    """穴掘り法で迷路を作り、壁を一部抜いてループ(フローティングウォール)を作る。

    loops: 抜く内壁の割合。black: 黒タイルの割合(全ての通常マスに到達できるものだけ採用)。
    """
    rng = random.Random(seed)
    m = Maze(w, h)
    m.hwalls[:, :] = True
    m.vwalls[:, :] = True
    m.start = (rng.randrange(w), 0) if h > 1 else (0, 0)
    stack = [m.start]
    seen = {m.start}
    while stack:
        x, y = stack[-1]
        opts = [d for d in range(4) if m.inside(x + DX[d], y + DY[d]) and (x + DX[d], y + DY[d]) not in seen]
        if not opts:
            stack.pop()
            continue
        d = rng.choice(opts)
        m.set_wall(x, y, d, False)
        n = (x + DX[d], y + DY[d])
        seen.add(n)
        stack.append(n)
    inner = [(x, y, d) for y in range(h) for x in range(w) for d in (0, 1)
             if m.inside(x + DX[d], y + DY[d]) and m.has_wall(x, y, d)]
    rng.shuffle(inner)
    for x, y, d in inner[: int(len(inner) * loops)]:
        m.set_wall(x, y, d, False)
    cells = [(x, y) for y in range(h) for x in range(w) if (x, y) != m.start]
    rng.shuffle(cells)
    want = int(w * h * black)
    for c in cells:
        if want <= 0:
            break
        x, y = c
        m.tiles[y][x] = "black"
        if len(m.reachable()) != w * h - sum(r.count("black") for r in m.tiles):
            m.tiles[y][x] = "normal"
        else:
            want -= 1
    for c in cells:
        x, y = c
        if m.tiles[y][x] == "normal" and rng.random() < swamp:
            m.tiles[y][x] = "swamp"
    m.start_dir = 0
    m.name = f"random {w}x{h} seed={seed}"
    return m


def _from_ascii(rows, name):
    """テキストから迷路を作る。'+'角 '-'/'|'壁 'S'スタート 'B'黒 'W'沼 'C'チェックポイント。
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
}


def preset(name) -> Maze:
    return _from_ascii(PRESETS[name], name)
