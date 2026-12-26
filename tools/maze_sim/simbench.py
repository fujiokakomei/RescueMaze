"""物理シミュレーションでの総合テスト(壁判定・自己位置・衝突・完走)。
使い方: python simbench.py [迷路の数] [幅] [高さ] [ノイズ倍率]
"""
import math
import sys
from concurrent.futures import ProcessPoolExecutor

from rcj_maze.config import SimConfig
from rcj_maze.maze import generate
from rcj_maze.planner import FornaxPlanner
from rcj_maze.simulation import Simulation


def one(args):
    seed, w, h, k = args
    m = generate(w, h, loops=0.12, black=0.04, swamp=0.04, seed=1000 + seed)
    cfg = SimConfig(seed=seed)
    L, R = cfg.lidar, cfg.robot
    L.sigma_abs *= k
    L.sigma_rel *= k
    L.dropout = min(0.9, L.dropout * k)
    R.odo_scale_sigma *= k
    R.gyro_drift *= k
    R.slip_noise *= k
    s = Simulation(m, FornaxPlanner(), cfg, time_limit=1500).run()
    return seed, s


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 24
    w = int(sys.argv[2]) if len(sys.argv) > 2 else 8
    h = int(sys.argv[3]) if len(sys.argv) > 3 else 6
    k = float(sys.argv[4]) if len(sys.argv) > 4 else 1.0
    with ProcessPoolExecutor() as ex:
        res = list(ex.map(one, [(i, w, h, k) for i in range(n)]))
    ok = 0
    for seed, s in res:
        good = s.returned and s.coverage == 1 and s.wall_errors == 0 and s.collisions == 0
        ok += good
        print(f"seed={seed:3d} {'OK ' if good else 'NG '} t={s.t:6.1f}s moves={s.moves:3d} cover={s.coverage:.2f} "
              f"ret={s.returned} coll={s.collisions} wall_err={s.wall_errors}/{s.walls_checked} "
              f"max_pos_err={s.max_pose_err * 100:.1f}cm {s.errors[:3]}")
    walls = sum(s.walls_checked for _, s in res)
    errs = sum(s.wall_errors for _, s in res)
    print(f"合格 {ok}/{n}  壁判定 {walls - errs}/{walls} 正解  最大位置誤差 {max(s.max_pose_err for _, s in res) * 100:.1f}cm")


if __name__ == "__main__":
    main()
