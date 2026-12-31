"""ロボットの地図座標(スタート基準)と、迷路の正解座標の変換。
セルは (x, y, 階)。ロボットの階はスタートした階が 0、迷路の階は一番下が 0。"""
import math

from .config import TILE

DX = (0, 1, 0, -1)
DY = (1, 0, -1, 0)


def rot_cell(v, k):
    """ベクトル v を時計回りに 90°×k 回す(北→東→南→西)。"""
    x, y = v
    for _ in range(k % 4):
        x, y = y, -x
    return x, y


class Frame:
    """ロボット座標 (スタート=(0,0,0), 正面=北) ⇔ 迷路座標。"""

    def __init__(self, maze):
        self.start = maze.start
        self.k = maze.start_dir

    def cell_to_true(self, c):
        x, y = rot_cell(c[:2], self.k)
        return (self.start[0] + x, self.start[1] + y, self.start[2] + (c[2] if len(c) > 2 else 0))

    def dir_to_true(self, d):
        return (d + self.k) % 4

    def true_to_cell(self, c):
        x, y = rot_cell((c[0] - self.start[0], c[1] - self.start[1]), -self.k)
        return (x, y, (c[2] if len(c) > 2 else 0) - self.start[2])

    def point_to_true(self, x, y):
        """ロボット地図座標の点 [m] → 迷路ワールド座標 [m]。"""
        rx, ry = rot_cell((x, y), self.k)
        return ((self.start[0] + 0.5) * TILE + rx, (self.start[1] + 0.5) * TILE + ry)

    def pose_to_true(self, pose):
        x, y = self.point_to_true(pose[0], pose[1])
        return (x, y, pose[2] - self.k * math.pi / 2)

    def true_pose_to_map(self, pose):
        x = pose[0] - (self.start[0] + 0.5) * TILE
        y = pose[1] - (self.start[1] + 0.5) * TILE
        mx, my = rot_cell((x, y), -self.k)
        return (mx, my, pose[2] + self.k * math.pi / 2)


def points_to_true(frame, P):
    """ロボット地図座標の点群 (N,2) → 迷路ワールド座標 (N,2)。"""
    import numpy as np
    x, y = P[:, 0], P[:, 1]
    for _ in range(frame.k % 4):
        x, y = y, -x
    return np.column_stack([(frame.start[0] + 0.5) * TILE + x, (frame.start[1] + 0.5) * TILE + y])
