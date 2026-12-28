"""大きさの違う100個の迷路(幅5〜14 x 高さ5〜14 の全組み合わせ)で3方式を比べる。
マス単位・センサー完璧。迷路の条件は bench.py と同じ(ループ12%, 黒4%, 沼3%)。
使い方: python bench_sizes.py [出力する.md] [最初のシード]
"""
import statistics as st
import sys
from concurrent.futures import ProcessPoolExecutor

from rcj_maze.gridsim import GridRobot
from rcj_maze.maze import generate
from rcj_maze.planner import PLANNERS

NAMES = ["Fornax(近道あり)", "右手法+最短(Explorer)", "拡張左手法"]
BASE = "右手法+最短(Explorer)"
SIZES = sorted(((w, h) for w in range(5, 15) for h in range(5, 15)), key=lambda s: (s[0] * s[1], s))
BANDS = [("小 (25〜60マス)", 0, 60), ("中 (61〜110マス)", 61, 110), ("大 (111〜196マス)", 111, 999)]


def run(maze, planner):
    """(帰還までの時間, 全マス探索が終わった時間, 移動マス数, 90°旋回数, 完走したか)"""
    g = GridRobot(maze, planner, max_moves=20000)
    explored = None
    while True:
        t = g.res.time
        more = g.step()
        if explored is None and planner.phase != "explore":
            explored = t        # この時点で未訪問マスが無くなり、帰還を始めた
        if not more:
            break
    r = g.res
    # 小数の足し算の誤差で同着を見落とさないよう 0.1 秒に丸める
    return round(r.time, 1), round(explored, 1), r.moves, r.turns, r.coverage == 1 and r.returned and r.finished


def one(args):
    seed, w, h = args
    m = generate(w, h, loops=0.12, black=0.04, swamp=0.03, seed=seed)
    return {n: run(m, PLANNERS[n]()) for n in NAMES}


def simulate(seed0=0):
    with ProcessPoolExecutor() as ex:
        return list(ex.map(one, [(seed0 + i, w, h) for i, (w, h) in enumerate(SIZES)]))


def report(rows, seed0=0):
    mean = lambda n, i, rs: st.mean(r[n][i] for r in rs)
    ratio = lambda n, rs: st.mean(r[n][0] / r[BASE][0] for r in rs)
    best = [min(r[n][0] for n in NAMES) for r in rows]
    wins = {n: sum(r[n][0] == b for r, b in zip(rows, best)) for n in NAMES}
    out = ["# 探索方式の比較: 大きさの違う100個の迷路", "",
           "幅5〜14 x 高さ5〜14 の全組み合わせを1個ずつ。マス単位・センサー完璧、ループ12%・黒4%・沼3%、"
           f"シード {seed0}〜{seed0 + len(rows) - 1}。時間は 1マス1.8秒・90°旋回0.9秒・沼+3秒 の目安。", "",
           "## まとめ", "",
           "| 方式 | 帰還までの平均 | 中央値 | 探索完了までの平均 | 平均移動マス | 平均旋回(90°) | 基準比 | 最速の回数(同着含む) | 完走 |",
           "|---|--:|--:|--:|--:|--:|--:|--:|--:|"]
    for n in NAMES:
        out.append(f"| {n} | {mean(n, 0, rows):.1f} 秒 | {st.median(r[n][0] for r in rows):.1f} 秒 | {mean(n, 1, rows):.1f} 秒 "
                   f"| {mean(n, 2, rows):.1f} | {mean(n, 3, rows):.1f} | {ratio(n, rows):.3f} | {wins[n]} | {sum(r[n][4] for r in rows)}/{len(rows)} |")
    out += ["", f"基準比 = 迷路ごとに {BASE} の時間で割った値の平均(小さいほど速い)。", "",
            "## 大きさ別 (帰還までの平均時間、かっこ内は基準比)", "",
            "| 大きさ | 迷路数 | " + " | ".join(NAMES) + " |", "|---|--:|" + "--:|" * len(NAMES)]
    for label, lo, hi in BANDS:
        rs = [r for r, (w, h) in zip(rows, SIZES) if lo <= w * h <= hi]
        out.append(f"| {label} | {len(rs)} | " + " | ".join(f"{mean(n, 0, rs):.1f} 秒 ({ratio(n, rs):.3f})" for n in NAMES) + " |")
    out += ["", "## 全100個 (帰還までの秒数、太字 = 最速)", "",
            "| # | 幅x高さ | マス数 | " + " | ".join(NAMES) + " |", "|--:|:-:|--:|" + "--:|" * len(NAMES)]
    for i, (r, (w, h), b) in enumerate(zip(rows, SIZES, best), 1):
        cells = [f"**{r[n][0]:.1f}**" if r[n][0] == b else f"{r[n][0]:.1f}" for n in NAMES]
        out.append(f"| {i} | {w}x{h} | {w * h} | " + " | ".join(cells) + " |")
    return "\n".join(out) + "\n"


if __name__ == "__main__":
    seed0 = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    text = report(simulate(seed0), seed0)
    if len(sys.argv) > 1:
        with open(sys.argv[1], "w", encoding="utf-8") as f:
            f.write(text)
    print(text)
