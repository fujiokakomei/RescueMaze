"""マス単位の高速シミュレーション(センサーは完璧と仮定)。探索アルゴリズムの比較用。"""
from __future__ import annotations

from dataclasses import dataclass, field

from .frames import Frame
from .planner import DX, DY, Knowledge, rel_dir

# 実機の目安の所要時間 [s]
T_MOVE = 1.8       # 1マス前進 (0.2m/s + 加減速 + 停止してスキャン)
T_TURN = 0.9       # 90°旋回
T_SWAMP = 3.0      # 沼のマスに入る時の追加時間


@dataclass
class GridResult:
    planner: str
    moves: int = 0
    turns: int = 0
    time: float = 0.0
    coverage: float = 0.0
    returned: bool = False
    finished: bool = False
    fallbacks: int = 0
    black_hits: int = 0
    trace: list = field(default_factory=list)


class GridRobot:
    """1ステップずつ進められるマス単位のロボット(GUI のグリッドモードでも使う)。"""

    def __init__(self, maze, planner, max_moves=3000):
        self.maze = maze
        self.planner = planner
        planner.reset()
        self.f = Frame(maze)
        self.k = Knowledge()
        self.cur = (0, 0)
        self.heading = 0
        self.max_moves = max_moves
        self.res = GridResult(planner.name)
        self.done = False
        self._sense()

    def _sense(self):
        t = self.f.cell_to_true(self.cur)
        self.k.visit(self.cur)
        for d in range(4):
            self.k.set_wall(self.cur, d, self.maze.has_wall(*t, self.f.dir_to_true(d)))
        self.res.trace.append(self.cur)

    def step(self):
        if self.done:
            return False
        nxt = self.planner.choose(self.k, self.cur, self.heading)
        if nxt is None or self.res.moves >= self.max_moves:
            self._finish(nxt is None)
            return False
        d = next(d for d in range(4) if (self.cur[0] + DX[d], self.cur[1] + DY[d]) == nxt)
        r = rel_dir(self.heading, d)
        nturn = {0: 0, 1: 1, 2: 2, 3: 1}[r]
        self.res.turns += nturn
        self.res.time += nturn * T_TURN + T_MOVE
        self.res.moves += 1
        self.heading = d
        tx, ty = self.f.cell_to_true(nxt)
        if self.maze.tile(tx, ty) == "black":
            # 黒タイル: 入りかけて床センサーで気づき、元のマスへ戻る
            self.k.mark_black(nxt)
            self.res.black_hits += 1
            self.res.time += T_MOVE
            return True
        if self.maze.tile(tx, ty) == "swamp":
            self.res.time += T_SWAMP
        self.cur = nxt
        self._sense()
        return True

    def _finish(self, finished):
        self.done = True
        r = self.res
        r.finished = finished
        r.returned = self.cur == (0, 0)
        reach = self.maze.reachable()
        seen = {self.f.cell_to_true(c) for c in self.k.visited}
        r.coverage = len(seen & reach) / len(reach)
        r.fallbacks = self.planner.fallbacks


def run_grid(maze, planner, max_moves=3000) -> GridResult:
    g = GridRobot(maze, planner, max_moves)
    while g.step():
        pass
    return g.res
