"""迷路探索。ロボットが知っていることだけ(Knowledge)を使って次のマスを決める。

FornaxPlanner は note の記事「Fornax 迷路探索アルゴリズム解説」(さばみそ, 2024) の方式:
  1. 各マスの訪問回数を数え、訪問回数が最も少ない隣のマスへ進む。
     同数なら 前 > 左 > 右 > 後 の順(直進優先)。
  2. 行き止まり対策: 3方向が壁のマスは壁とみなす(訪問回数 100)。それに囲まれたマスも同様に、
     変化がなくなるまで繰り返す。
  3. フローティングウォール対策: 分岐で選ばなかったマスを記録し、記録したマス同士と
     現在地との最短経路を求め、どの最短経路にも使われないマスを壁とみなす。
     記録したマスに着いたら記録から消す。
記事に書かれていない部分(このファイルでの補い):
  - 記録が無くなったら探索完了とし、既知の通路の最短経路でスタートへ戻る。
  - 進める隣マスが全て壁扱いになった時は、最寄りの記録マスへ最短経路で向かう(保険)。
    ランダム迷路450個の比較では、この保険が働かなくても全て完走した(bench.py)。

セルは (x, y, 階)。坂・階段は、通り抜けた先のセルを「隣のマス」として扱う(C++ の FornaxExplorer と同じ)。
"""
from __future__ import annotations

import heapq
from collections import deque
from dataclasses import dataclass, field

DX = (0, 1, 0, -1)
DY = (1, 0, -1, 0)
BIG = 100   # 記事の「任意の大きな数」


def step(c, d):
    return (c[0] + DX[d], c[1] + DY[d], c[2])


def edge_key(c, d):
    """辺を一意に表すキー (2マスで共有される辺は同じキーになる)。"""
    if d >= 2:
        c, d = step(c, d), d - 2
    return (*c, d)


@dataclass
class KnownSlope:
    """通ったことのある坂・階段。from_ から dir へ進むと tiles マスの坂を通って to に着く。"""
    from_: tuple
    to: tuple
    dir: int
    tiles: int
    kind: str = "ramp"


@dataclass
class Knowledge:
    """ロボットの地図。セルはスタート=(0,0,0)、スタート時の正面=北(0)、階は上が +1・下が -1。"""
    walls: dict = field(default_factory=dict)     # edge_key → True(壁)/False(通れる)
    visited: set = field(default_factory=set)
    black: set = field(default_factory=set)
    counts: dict = field(default_factory=dict)    # 訪問回数
    start: tuple = (0, 0, 0)
    blocked: set = field(default_factory=set)     # 障害物で入れないマス
    no_pass: set = field(default_factory=set)     # 障害物で通れない辺 (edge_key)
    slopes: dict = field(default_factory=dict)    # (セル, 方向) → KnownSlope。両側から引ける
    slope_cells: set = field(default_factory=set)

    version: int = 0                              # 地図が変わるたびに増える
    _adj: dict = field(default_factory=dict, repr=False)
    _adj_sig: tuple = None

    def wall(self, c, d):
        return self.walls.get(edge_key(c, d))      # None = 未確認

    def set_wall(self, c, d, val: bool):
        key = edge_key(c, d)
        if self.walls.get(key) != val:
            self.walls[key] = val
            self.version += 1

    def visit(self, c):
        if c not in self.visited:
            self.version += 1
        self.visited.add(c)
        self.counts[c] = self.counts.get(c, 0) + 1

    def mark_black(self, c):
        if c not in self.black:
            self.black.add(c)
            self.version += 1

    def mark_blocked(self, c, d):
        """c から d へ、障害物で進めなかった。
        行ったことのないマスはマスごと入れないとみなす(ファームウェアの markObstacle と同じ)。
        行ったことのあるマスまでふさぐと帰り道が無くなることがあるので、その辺だけ通れないとする。"""
        n = step(c, d)
        if n in self.visited:
            self.no_pass.add(edge_key(c, d))
        else:
            self.blocked.add(n)
        self.version += 1

    def add_slope(self, c, d, floor_change, tiles, kind):
        """c から d へ進んで、tiles マスの坂を通り抜けた。着いたセルを返す。"""
        known = self.slopes.get((c, d))
        if known:
            return known.to if known.from_ == c and known.dir == d else known.from_
        to = (c[0] + DX[d] * (tiles + 1), c[1] + DY[d] * (tiles + 1), c[2] + floor_change)
        self.slopes[(c, d)] = self.slopes[(to, (d + 2) % 4)] = KnownSlope(c, to, d, tiles, kind)
        for i in range(1, tiles + 1):
            for f in (c[2], to[2]):
                self.slope_cells.add((c[0] + DX[d] * i, c[1] + DY[d] * i, f))
        self.version += 1
        return to

    def neighbor(self, c, d):
        """c から d へ進んで着くセル。坂なら通り抜けた先。壁は見ない。"""
        s = self.slopes.get((c, d))
        if s is None:
            return step(c, d)
        return s.to if s.from_ == c and s.dir == d else s.from_

    def dir_to(self, c, n):
        """c から隣のマス n へ進む方向。"""
        return next(d for d, m in self.open_neighbors(c) if m == n)

    def move_cost(self, c, d):
        """1 マス = 1。坂は 1 マスあたり 2(ファームウェアは 200 で、坂をできるだけ避ける)。"""
        s = self.slopes.get((c, d))
        return 1 + 2 * s.tiles if s else 1

    def open_neighbors(self, c):
        sig = (self.version, len(self.black))
        if self._adj_sig != sig:
            self._adj = {}
            self._adj_sig = sig
        out = self._adj.get(c)
        if out is None:
            out = []
            for d in range(4):
                n = self.neighbor(c, d)
                if self.wall(c, d) is not False or n in self.black or n in self.blocked:
                    continue
                if (c, d) not in self.slopes and (n in self.slope_cells or edge_key(c, d) in self.no_pass):
                    continue
                out.append((d, n))
            self._adj[c] = out
        return out

    def can_go(self, c, d):
        return any(e == d for e, _ in self.open_neighbors(c))

    def unexplored(self):
        """通れると分かっていて、まだ行っていないマス。"""
        out = set()
        for c in self.visited:
            for _, n in self.open_neighbors(c):
                if n not in self.visited:
                    out.add(n)
        return out


def bfs(k: Knowledge, src, blocked=frozenset(), nodes=None):
    """既知の通路での最短距離と親。nodes を指定するとその中だけを通る。"""
    dist = {src: 0}
    par = {src: None}
    q = deque([src])
    while q:
        c = q.popleft()
        if c not in k.visited:
            continue            # 未訪問マスの先の壁は分からない
        for _, n in k.open_neighbors(c):
            if n in dist or n in blocked or (nodes is not None and n not in nodes):
                continue
            dist[n] = dist[c] + 1
            par[n] = c
            q.append(n)
    return dist, par


def cheapest(k: Knowledge, src):
    """既知の通路での最小コストと親。坂が無ければ bfs と同じ結果になる。"""
    dist = {src: 0}
    par = {src: None}
    heap = [(0, 0, src)]
    order = 0
    while heap:
        g, _, c = heapq.heappop(heap)
        if g > dist[c] or c not in k.visited:
            continue
        for d, n in k.open_neighbors(c):
            gn = g + k.move_cost(c, d)
            if n not in dist or gn < dist[n]:
                dist[n], par[n] = gn, c
                order += 1
                heapq.heappush(heap, (gn, order, n))
    return dist, par


def path_to(par, dst):
    out = []
    while dst is not None:
        out.append(dst)
        dst = par[dst]
    return out[::-1]


def rel_dir(heading, d):
    """絶対方向 d が heading から見て 0=前 1=右 2=後 3=左。"""
    return (d - heading) % 4


class Planner:
    name = "base"
    PRIORITY = (0, 3, 1, 2)      # 前, 左, 右, 後(相対方向の値)

    def __init__(self):
        self.phase = "explore"   # explore → return → done
        self.virtual = set()     # 壁とみなしたマス
        self.records = set()
        self.fallbacks = 0

    def reset(self):
        self.__init__()

    # -- 共通 --
    def _rank(self, heading, d):
        return self.PRIORITY.index(rel_dir(heading, d))

    def choose(self, k: Knowledge, cur, heading):
        """次に進むマスを返す。完了したら None。"""
        self.update(k, cur)
        if self.phase == "explore" and not self.has_frontier(k):
            self.phase = "return"
        if self.phase == "return":
            if cur == k.start:
                self.phase = "done"
                return None
            dist, par = cheapest(k, cur)
            if k.start not in dist:
                self.phase = "done"      # 障害物で帰り道がふさがった
                return None
            return path_to(par, k.start)[1]
        if self.phase == "done":
            return None
        return self.explore_step(k, cur, heading)

    def update(self, k, cur):
        pass

    def has_frontier(self, k):
        return bool(k.unexplored())

    def _goto_nearest(self, k, cur, targets):
        self.fallbacks += 1
        dist, par = cheapest(k, cur)
        best = min((dist[t], t) for t in targets if t in dist) if any(t in dist for t in targets) else None
        if best is None:
            return None
        return path_to(par, best[1])[1]


class LeftHandPlanner(Planner):
    """比較用: 訪問回数つきの拡張左手法(同数なら 左 > 前 > 右 > 後)。"""
    name = "拡張左手法"
    PRIORITY = (3, 0, 1, 2)

    def explore_step(self, k, cur, heading):
        cands = [(k.counts.get(n, 0), self._rank(heading, d), n) for d, n in k.open_neighbors(cur)]
        if not cands:
            return None
        return min(cands)[2]


class FornaxPlanner(Planner):
    name = "Fornax(直進優先)"

    def __init__(self, deadend=True, prune=True, fallback_count=None):
        super().__init__()
        self.use_deadend = deadend
        self.use_prune = prune
        self.fallback_count = fallback_count

    def reset(self):
        self.__init__(self.use_deadend, self.use_prune, self.fallback_count)

    def update(self, k, cur):
        # 記録: 現在地から行ける未訪問マス。着いたマスは消す
        self.records.discard(cur)
        self.records -= k.visited
        self.records -= k.black
        self.records -= k.blocked
        self.records -= k.slope_cells
        for _, n in k.open_neighbors(cur):
            if n not in k.visited:
                self.records.add(n)
        self.virtual = set()
        if self.use_deadend:
            self._fill_deadends(k, cur)
        if self.use_prune:
            self._prune(k, cur)

    def has_frontier(self, k):
        return bool(self.records)

    def _fill_deadends(self, k, cur):
        changed = True
        while changed:
            changed = False
            for c in k.visited:
                if c in self.virtual or c == cur or c == k.start:
                    continue
                blocked = 0
                for d in range(4):
                    n = k.neighbor(c, d)
                    w = k.wall(c, d)
                    if w is True or n in k.black or n in self.virtual or (w is False and not k.can_go(c, d)):
                        blocked += 1
                    elif w is None:
                        blocked = -9   # 壁が未確認の辺があるマスは判定しない
                if blocked >= 3 and not (self.records & {step(c, d) for d in range(4)}):
                    self.virtual.add(c)
                    changed = True

    def _prune(self, k, cur):
        terms = list(self.records) + [cur]
        if len(terms) < 2:
            return
        nodes = (k.visited | self.records) - self.virtual
        nodes.add(cur)
        used = set()
        for i, a in enumerate(terms):
            # 未訪問の記録マスは自分の壁が分からないので、隣の訪問済みマスから辿る
            dist, par = bfs(k, a, nodes=nodes) if a in k.visited else self._bfs_from_record(k, a, nodes)
            # a を根とする最短経路木で、各終点から根まで辿って印を付ける(印に当たったら打ち切り)
            mark = set()
            for b in terms[i + 1:]:
                c = b if b in par else None
                while c is not None and c not in mark:
                    mark.add(c)
                    c = par[c]
            used |= mark
        for c in k.visited:
            if c not in used and c != cur and c not in self.virtual:
                self.virtual.add(c)

    @staticmethod
    def _bfs_from_record(k, rec, nodes):
        """記録マス(未訪問)を出発点とする BFS。隣の訪問済みマスとの間が通れるものだけ繋ぐ。"""
        dist = {rec: 0}
        par = {rec: None}
        q = deque()
        for d in range(4):
            n = k.neighbor(rec, d)
            if n in k.visited and n in nodes and k.can_go(n, (d + 2) % 4):
                dist[n] = 1
                par[n] = rec
                q.append(n)
        while q:
            c = q.popleft()
            if c not in k.visited:
                continue
            for _, n in k.open_neighbors(c):
                if n in dist or n not in nodes:
                    continue
                dist[n] = dist[c] + 1
                par[n] = c
                q.append(n)
        return dist, par

    def explore_step(self, k, cur, heading):
        cands = [(k.counts.get(n, 0), self._rank(heading, d), n)
                 for d, n in k.open_neighbors(cur) if n not in self.virtual]
        if cands:
            best = min(cands)
            # 保険: 周りが全部訪問済みで記録マスが遠い時は最短経路で向かう
            if self.fallback_count is not None and best[0] >= self.fallback_count:
                nxt = self._goto_nearest(k, cur, self.records)
                if nxt is not None:
                    return nxt
            return best[2]
        return self._goto_nearest(k, cur, self.records)


class RightHandNearestPlanner(Planner):
    """今のロボットのファームウェア(mapping/src/Explorer)と同じ考え方:
    隣に未探索のマスがあれば 右 > 前 > 左 > 後、なければ一番近い未探索マスへ最短経路。"""
    name = "右手法+最短(Explorer)"
    PRIORITY = (1, 0, 3, 2)

    def explore_step(self, k, cur, heading):
        cands = [(self._rank(heading, d), n) for d, n in k.open_neighbors(cur) if n not in k.visited]
        if cands:
            return min(cands)[1]
        return self._goto_nearest(k, cur, k.unexplored())


# C++ の FornaxExplorer と対応:
#   "Fornax(直進優先)"  = Options の既定値
#   "Fornax(近道あり)"  = shortcutWhenVisited = true(隣が全部訪問済みなら最寄りの記録マスへ最短経路)
PLANNERS = {"Fornax(直進優先)": FornaxPlanner,
            "Fornax(近道あり)": lambda: FornaxPlanner(fallback_count=1),
            "右手法+最短(Explorer)": RightHandNearestPlanner,
            "拡張左手法": LeftHandPlanner,
            "Fornax(行き止まり処理なし)": lambda: FornaxPlanner(deadend=False, prune=False)}
