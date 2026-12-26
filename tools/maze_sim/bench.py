"""探索アルゴリズムの比較(マス単位・センサー完璧)。
使い方: python bench.py [迷路の数] [幅] [高さ]
"""
import statistics as st
import sys
from concurrent.futures import ProcessPoolExecutor

from rcj_maze.gridsim import run_grid
from rcj_maze.maze import generate
from rcj_maze.planner import PLANNERS

VARIANTS = PLANNERS
BASE = "右手法+最短(Explorer)"   # 今のロボットのファームウェアと同じ考え方


def one(args):
    seed, w, h = args
    m = generate(w, h, loops=0.12, black=0.04, swamp=0.03, seed=seed)
    out = {}
    for name, P in VARIANTS.items():
        r = run_grid(m, P())
        out[name] = (r.time, r.moves, r.turns, r.coverage == 1 and r.returned and r.finished, r.fallbacks)
    return out


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 200
    w = int(sys.argv[2]) if len(sys.argv) > 2 else 10
    h = int(sys.argv[3]) if len(sys.argv) > 3 else 8
    with ProcessPoolExecutor() as ex:
        rows = list(ex.map(one, [(s, w, h) for s in range(n)]))
    base = [r[BASE][0] for r in rows]
    print(f"迷路 {n} 個 ({w}x{h}, ループ12%, 黒4%, 沼3%)  基準 = {BASE}")
    print(f"{'方式':<30}{'平均時間':>8}{'中央値':>8}{'基準比':>8}{'勝率':>7}{'失敗':>5}{'保険':>6}")
    for name in VARIANTS:
        t = [r[name][0] for r in rows]
        ratio = st.mean(a / b for a, b in zip(t, base))
        win = sum(a < b for a, b in zip(t, base)) / n
        fail = sum(not r[name][3] for r in rows)
        fb = st.mean(r[name][4] for r in rows)
        print(f"{name:<30}{st.mean(t):8.1f}{st.median(t):8.1f}{ratio:8.3f}{win:7.0%}{fail:5d}{fb:6.2f}")


if __name__ == "__main__":
    main()
