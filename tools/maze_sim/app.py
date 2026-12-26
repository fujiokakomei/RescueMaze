"""RCJ Rescue Maze シミュレーター(迷路エディター / シミュレーション / 実機 LiDAR)。
起動: python app.py
"""
from __future__ import annotations

import argparse
import math
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import numpy as np

from rcj_maze.config import TILE, SimConfig
from rcj_maze.frames import Frame, points_to_true
from rcj_maze.gridsim import GridRobot
from rcj_maze.lidar import TminiPlus
from rcj_maze.maze import DIR_NAMES, PRESETS, Maze, generate, preset
from rcj_maze.perception import Localizer, detect_walls
from rcj_maze.planner import PLANNERS
from rcj_maze.simulation import Simulation

FONT = ("Yu Gothic UI", 10)
FONT_B = ("Yu Gothic UI", 10, "bold")
TILE_COLORS = {"normal": "#ffffff", "black": "#222222", "swamp": "#c9a46b", "checkpoint": "#c0c8d4"}
DX = (0, 1, 0, -1)
DY = (1, 0, -1, 0)


class View:
    """ワールド座標 [m] ⇔ キャンバス座標。"""

    def __init__(self, canvas: tk.Canvas, maze: Maze, margin=24):
        self.c = canvas
        self.m = margin
        self.fit(maze)

    def fit(self, maze):
        self.maze = maze
        cw = max(self.c.winfo_width(), 400)
        ch = max(self.c.winfo_height(), 300)
        self.s = min((cw - 2 * self.m) / (maze.w * TILE), (ch - 2 * self.m) / (maze.h * TILE))
        self.ox = (cw - maze.w * TILE * self.s) / 2
        self.oy = (ch + maze.h * TILE * self.s) / 2

    def xy(self, x, y):
        return self.ox + x * self.s, self.oy - y * self.s

    def inv(self, X, Y):
        return (X - self.ox) / self.s, (self.oy - Y) / self.s

    def edge(self, cx, cy, d):
        """セル (cx, cy) の d 辺の線分(キャンバス座標)。"""
        x0, y0 = cx * TILE, cy * TILE
        if d == 0:
            a, b = (x0, y0 + TILE), (x0 + TILE, y0 + TILE)
        elif d == 2:
            a, b = (x0, y0), (x0 + TILE, y0)
        elif d == 1:
            a, b = (x0 + TILE, y0), (x0 + TILE, y0 + TILE)
        else:
            a, b = (x0, y0), (x0, y0 + TILE)
        return (*self.xy(*a), *self.xy(*b))

    def draw_maze(self, tag="maze", wall_color="#333333", width=4, grid=True):
        c, mz = self.c, self.maze
        c.delete(tag)
        for y in range(mz.h):
            for x in range(mz.w):
                X0, Y0 = self.xy(x * TILE, (y + 1) * TILE)
                X1, Y1 = self.xy((x + 1) * TILE, y * TILE)
                t = mz.tile(x, y)
                c.create_rectangle(X0, Y0, X1, Y1, fill=TILE_COLORS[t], outline="#e4e4e4" if grid else "", tags=tag)
                if t == "checkpoint":
                    c.create_text((X0 + X1) / 2, (Y0 + Y1) / 2, text="CP", fill="#555", font=FONT, tags=tag)
        for x0, y0, x1, y1 in mz.wall_segments():
            c.create_line(*self.xy(x0, y0), *self.xy(x1, y1), width=width, fill=wall_color, capstyle="projecting", tags=tag)
        sx, sy = mz.cell_center(*mz.start)
        X, Y = self.xy(sx, sy)
        r = TILE * self.s * 0.3
        c.create_oval(X - r, Y - r, X + r, Y + r, outline="#2a9d4a", width=2, tags=tag)
        d = mz.start_dir
        c.create_line(X, Y, X + DX[d] * r * 1.3, Y - DY[d] * r * 1.3, fill="#2a9d4a", width=2, arrow="last", tags=tag)
        c.create_text(X, Y, text="S", fill="#2a9d4a", font=FONT_B, tags=tag)


# ====================================================================== エディター
class EditorTab(ttk.Frame):
    def __init__(self, master, app):
        super().__init__(master)
        self.app = app
        self.canvas = tk.Canvas(self, bg="#f4f4f4", highlightthickness=0)
        self.canvas.pack(side="left", fill="both", expand=True)
        p = ttk.Frame(self, padding=8)
        p.pack(side="right", fill="y")
        self.tool = tk.StringVar(value="wall")
        ttk.Label(p, text="クリックで編集", font=FONT_B).pack(anchor="w")
        for val, txt in (("wall", "壁(辺をクリック/ドラッグ)"), ("black", "黒タイル"), ("swamp", "沼"),
                         ("checkpoint", "チェックポイント"), ("start", "スタート位置")):
            ttk.Radiobutton(p, text=txt, value=val, variable=self.tool).pack(anchor="w")
        ttk.Button(p, text="スタートの向きを回す", command=self.rotate_start).pack(fill="x", pady=(4, 8))

        ttk.Label(p, text="新しい迷路", font=FONT_B).pack(anchor="w")
        f = ttk.Frame(p)
        f.pack(fill="x")
        self.w = tk.IntVar(value=8)
        self.h = tk.IntVar(value=6)
        ttk.Label(f, text="幅").pack(side="left")
        ttk.Spinbox(f, from_=2, to=30, width=4, textvariable=self.w).pack(side="left")
        ttk.Label(f, text="高さ").pack(side="left")
        ttk.Spinbox(f, from_=2, to=30, width=4, textvariable=self.h).pack(side="left")
        ttk.Button(p, text="空の迷路", command=self.new_empty).pack(fill="x", pady=2)
        f = ttk.Frame(p)
        f.pack(fill="x")
        self.loops = tk.DoubleVar(value=0.12)
        self.blackp = tk.DoubleVar(value=0.04)
        ttk.Label(f, text="ループ").pack(side="left")
        ttk.Spinbox(f, from_=0, to=0.6, increment=0.04, width=5, textvariable=self.loops).pack(side="left")
        ttk.Label(f, text="黒").pack(side="left")
        ttk.Spinbox(f, from_=0, to=0.2, increment=0.02, width=5, textvariable=self.blackp).pack(side="left")
        ttk.Button(p, text="ランダム生成", command=self.new_random).pack(fill="x", pady=2)
        self.preset = tk.StringVar(value=list(PRESETS)[0])
        ttk.Combobox(p, textvariable=self.preset, values=list(PRESETS), state="readonly").pack(fill="x", pady=(8, 2))
        ttk.Button(p, text="例題を読み込む", command=lambda: self.app.set_maze(preset(self.preset.get()))).pack(fill="x")

        ttk.Label(p, text="ファイル", font=FONT_B).pack(anchor="w", pady=(10, 0))
        ttk.Button(p, text="開く…", command=self.load).pack(fill="x", pady=2)
        ttk.Button(p, text="保存…", command=self.save).pack(fill="x", pady=2)
        ttk.Button(p, text="▶ この迷路でシミュレーション", command=lambda: app.nb.select(1)).pack(fill="x", pady=(14, 2))
        self.info = ttk.Label(p, text="", justify="left")
        self.info.pack(anchor="w", pady=8)

        self.view = None
        self._drag_val = None
        self.canvas.bind("<Configure>", lambda e: self.redraw())
        self.canvas.bind("<Button-1>", self.on_click)
        self.canvas.bind("<B1-Motion>", self.on_drag)
        self.canvas.bind("<ButtonRelease-1>", lambda e: setattr(self, "_drag_val", None))

    def redraw(self):
        mz = self.app.maze
        self.view = View(self.canvas, mz)
        self.view.draw_maze()
        n = len(mz.reachable())
        self.info.config(text=f"{mz.name}\n{mz.w}×{mz.h} マス\nスタートから行けるマス {n}\n"
                              f"スタート {mz.start} 向き {DIR_NAMES[mz.start_dir]}")

    def _hit(self, e):
        x, y = self.view.inv(e.x, e.y)
        fx, fy = x / TILE, y / TILE
        cx, cy = int(math.floor(fx)), int(math.floor(fy))
        if not self.app.maze.inside(cx, cy):
            return None
        ux, uy = fx - cx, fy - cy
        dists = {0: 1 - uy, 2: uy, 1: 1 - ux, 3: ux}
        d = min(dists, key=dists.get)
        return cx, cy, d, dists[d]

    def on_click(self, e):
        h = self._hit(e)
        if h is None:
            return
        cx, cy, d, dist = h
        mz = self.app.maze
        t = self.tool.get()
        if t == "wall":
            if dist < 0.25:
                nx, ny = cx + DX[d], cy + DY[d]
                if mz.inside(nx, ny):
                    self._drag_val = not mz.has_wall(cx, cy, d)
                    mz.set_wall(cx, cy, d, self._drag_val)
        elif t == "start":
            mz.start = (cx, cy)
            mz.tiles[cy][cx] = "normal"
        else:
            if (cx, cy) != mz.start:
                mz.tiles[cy][cx] = "normal" if mz.tiles[cy][cx] == t else t
        self.app.maze_changed()

    def on_drag(self, e):
        if self.tool.get() != "wall" or self._drag_val is None:
            return
        h = self._hit(e)
        if h is None or h[3] > 0.2:
            return
        cx, cy, d, _ = h
        mz = self.app.maze
        if mz.inside(cx + DX[d], cy + DY[d]) and mz.has_wall(cx, cy, d) != self._drag_val:
            mz.set_wall(cx, cy, d, self._drag_val)
            self.app.maze_changed()

    def rotate_start(self):
        self.app.maze.start_dir = (self.app.maze.start_dir + 1) % 4
        self.app.maze_changed()

    def new_empty(self):
        self.app.set_maze(Maze(self.w.get(), self.h.get(), name="新しい迷路"))

    def new_random(self):
        seed = int(time.time() * 1000) % 100000
        self.app.set_maze(generate(self.w.get(), self.h.get(), loops=self.loops.get(), black=self.blackp.get(),
                                   swamp=0.03, seed=seed))

    def load(self):
        p = filedialog.askopenfilename(filetypes=[("迷路 JSON", "*.json")])
        if p:
            self.app.set_maze(Maze.load(p))

    def save(self):
        p = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("迷路 JSON", "*.json")])
        if p:
            self.app.maze.save(p)


# ====================================================================== シミュレーション
class SimTab(ttk.Frame):
    SPEEDS = {"×1 (実時間)": 1, "×4": 4, "×16": 16, "最大": 0}

    def __init__(self, master, app):
        super().__init__(master)
        self.app = app
        self.canvas = tk.Canvas(self, bg="#f4f4f4", highlightthickness=0)
        self.canvas.pack(side="left", fill="both", expand=True)
        p = ttk.Frame(self, padding=8)
        p.pack(side="right", fill="y")
        ttk.Label(p, text="探索方式", font=FONT_B).pack(anchor="w")
        self.planner = tk.StringVar(value=list(PLANNERS)[0])
        ttk.Combobox(p, textvariable=self.planner, values=list(PLANNERS), state="readonly").pack(fill="x")
        ttk.Label(p, text="シミュレーション", font=FONT_B).pack(anchor="w", pady=(8, 0))
        self.mode = tk.StringVar(value="physics")
        ttk.Radiobutton(p, text="物理 (LiDAR・走行を模擬)", value="physics", variable=self.mode,
                        command=self.reset).pack(anchor="w")
        ttk.Radiobutton(p, text="マス単位 (探索だけ・高速)", value="grid", variable=self.mode,
                        command=self.reset).pack(anchor="w")
        f = ttk.Frame(p)
        f.pack(fill="x", pady=2)
        ttk.Label(f, text="速度").pack(side="left")
        self.speed = tk.StringVar(value="×4")
        ttk.Combobox(f, textvariable=self.speed, values=list(self.SPEEDS), state="readonly", width=10).pack(side="left")
        f = ttk.Frame(p)
        f.pack(fill="x", pady=2)
        ttk.Label(f, text="乱数").pack(side="left")
        self.seed = tk.IntVar(value=0)
        ttk.Spinbox(f, from_=0, to=9999, width=6, textvariable=self.seed).pack(side="left")
        ttk.Label(f, text="ノイズ×").pack(side="left")
        self.noise = tk.DoubleVar(value=1.0)
        ttk.Spinbox(f, from_=0, to=5, increment=0.5, width=4, textvariable=self.noise).pack(side="left")
        f = ttk.Frame(p)
        f.pack(fill="x", pady=6)
        self.btn = ttk.Button(f, text="▶ 開始", command=self.toggle)
        self.btn.pack(side="left", expand=True, fill="x")
        ttk.Button(f, text="1歩", command=self.step_once, width=5).pack(side="left")
        ttk.Button(f, text="リセット", command=self.reset, width=7).pack(side="left")

        ttk.Label(p, text="表示", font=FONT_B).pack(anchor="w")
        self.show = {}
        for key, txt in (("points", "LiDAR の点"), ("map", "ロボットの地図(青=検出した壁)"),
                         ("counts", "訪問回数"), ("virtual", "壁とみなしたマス(斜線)"),
                         ("records", "記録した未訪問マス(黄)"), ("trail", "走行軌跡")):
            v = tk.BooleanVar(value=True)
            self.show[key] = v
            ttk.Checkbutton(p, text=txt, variable=v, command=self.redraw_dyn).pack(anchor="w")
        self.stats = ttk.Label(p, text="", justify="left", font=("Consolas", 9))
        self.stats.pack(anchor="w", pady=8)
        self.events = tk.Listbox(p, height=6, width=34, font=("Yu Gothic UI", 8))
        self.events.pack(fill="x")

        self.view = None
        self.running = False
        self.sim = None
        self.grid = None
        self._acc = 0.0
        self._last = time.perf_counter()
        self.canvas.bind("<Configure>", lambda e: self.redraw_all())

    # -- 制御 --
    def reset(self):
        self.running = False
        self.btn.config(text="▶ 開始")
        mz = self.app.maze
        P = PLANNERS[self.planner.get()]
        if self.mode.get() == "grid":
            self.grid = GridRobot(mz, P())
            self.sim = None
        else:
            cfg = SimConfig(seed=self.seed.get())
            k = self.noise.get()
            L, R = cfg.lidar, cfg.robot
            L.sigma_abs *= k
            L.sigma_rel *= k
            L.dropout = min(0.9, L.dropout * k)
            R.odo_scale_sigma *= k
            R.gyro_drift *= k
            R.slip_noise *= k
            self.sim = Simulation(mz.copy(), P(), cfg, time_limit=3600)
            self.grid = None
        self.events.delete(0, "end")
        self.redraw_all()

    def toggle(self):
        if self.sim is None and self.grid is None:
            self.reset()
        self.running = not self.running
        self.btn.config(text="⏸ 一時停止" if self.running else "▶ 再開")
        self._last = time.perf_counter()
        if self.running:
            self.after(10, self.loop)

    def step_once(self):
        if self.sim is None and self.grid is None:
            self.reset()
        if self.grid:
            self.grid.step()
        else:
            # 次のマスに着くまで進める
            n0 = len(self.sim.ex.wall_log)
            for _ in range(5000):
                if not self.sim.step() or len(self.sim.ex.wall_log) > n0:
                    break
        self.redraw_dyn()

    def loop(self):
        if not self.running:
            return
        now = time.perf_counter()
        el = min(now - self._last, 0.1)
        self._last = now
        sp = self.SPEEDS[self.speed.get()]
        alive = True
        t_end = now + 0.03
        if self.grid:
            n = 50 if sp == 0 else max(1, sp // 4)
            self._acc += el * (sp or 100) * 2
            while self._acc >= 1 and alive:
                alive = self.grid.step()
                self._acc -= 1
        else:
            dt = self.sim.cfg.dt
            self._acc += el * sp if sp else 1e9
            while self._acc >= dt and alive and time.perf_counter() < t_end:
                alive = self.sim.step()
                self._acc -= dt
            if not sp:
                self._acc = 0
        self.redraw_dyn()
        if not alive:
            self.running = False
            self.btn.config(text="▶ 開始")
            return
        self.after(15, self.loop)

    # -- 描画 --
    def redraw_all(self):
        self.view = View(self.canvas, self.app.maze)
        self.view.draw_maze(wall_color="#9a9a9a", width=5)
        self.redraw_dyn()

    def redraw_dyn(self):
        c, v = self.canvas, self.view
        if v is None:
            return
        c.delete("dyn")
        if self.grid:
            self._draw_knowledge(self.grid.k, self.grid.planner, self.grid.f, self.grid.cur)
            tc = self.grid.f.cell_to_true(self.grid.cur)
            x, y = self.app.maze.cell_center(*tc)
            th = math.pi / 2 - self.grid.f.dir_to_true(self.grid.heading) * math.pi / 2
            self._draw_robot((x, y, th), "#1f6feb")
            r = self.grid.res
            self.stats.config(text=f"方式 {self.grid.planner.name}\n段階 {self.grid.planner.phase}\n"
                                   f"移動 {r.moves} マス  旋回 {r.turns} 回\n推定時間 {r.time:.1f} 秒"
                                   + (f"\n完了: 網羅 {r.coverage:.0%} 帰還 {'○' if r.returned else '×'}" if self.grid.done else ""))
            return
        if self.sim is None:
            return
        s, ex = self.sim, self.sim.ex
        if self.show["trail"].get() and len(s.trail) > 1:
            pts = []
            for p in s.trail[-3000:]:
                pts += v.xy(*p)
            c.create_line(*pts, fill="#8fb3ff", width=1, tags="dyn")
        self._draw_knowledge(ex.k, ex.planner, s.frame, ex.cur)
        if self.show["points"].get() and len(ex.loc.last_pts):
            P = points_to_true(s.frame, ex.loc.last_pts)
            for x, y in P[:: 1 if len(P) < 900 else 2]:
                X, Y = v.xy(x, y)
                c.create_rectangle(X - 1, Y - 1, X + 1, Y + 1, outline="", fill="#e5484d", tags="dyn")
        self._draw_robot(s.robot.pose, "#1f6feb")
        self._draw_robot(s.true_est_pose(), "#f08c00", outline_only=True)
        st = s.stats
        pl = ex.planner
        self.stats.config(text=(
            f"時間 {s.t:6.1f} 秒   状態 {ex.state}\n"
            f"方式 {pl.name} ({pl.phase})\n"
            f"移動 {st.moves} マス  網羅 {len(ex.k.visited)} マス\n"
            f"壁の誤判定 {st.wall_errors}/{st.walls_checked}\n"
            f"位置の誤差 {st.pose_err * 100:4.1f} cm (最大 {st.max_pose_err * 100:.1f})\n"
            f"向きの誤差 {math.degrees(st.heading_err):4.1f}°   衝突 {st.collisions}\n"
            + (f"完了: 網羅 {st.coverage:.0%} 帰還 {'○' if st.returned else '×'}" if st.done else "")))
        evs = ex.events
        if self.events.size() != len(evs):
            self.events.delete(0, "end")
            for t, msg in evs[-50:]:
                self.events.insert("end", f"{t:6.1f}s {msg}")
            self.events.see("end")

    def _draw_robot(self, pose, color, outline_only=False):
        c, v = self.canvas, self.view
        x, y, th = pose
        X, Y = v.xy(x, y)
        r = 0.09 * v.s
        if outline_only:
            c.create_oval(X - r, Y - r, X + r, Y + r, outline=color, width=2, dash=(3, 2), tags="dyn")
        else:
            c.create_oval(X - r, Y - r, X + r, Y + r, fill="#a9c8ff", outline=color, width=2, tags="dyn")
        c.create_line(X, Y, X + r * 1.4 * math.cos(th), Y - r * 1.4 * math.sin(th), fill=color, width=3,
                      arrow="last", tags="dyn")

    def _draw_knowledge(self, k, planner, frame, cur):
        c, v = self.canvas, self.view
        cell_px = TILE * v.s

        def box(cell):
            tx, ty = frame.cell_to_true(cell)
            X0, Y0 = v.xy(tx * TILE, (ty + 1) * TILE)
            return X0, Y0, X0 + cell_px, Y0 + cell_px, tx, ty

        if self.show["virtual"].get():
            for cell in planner.virtual:
                X0, Y0, X1, Y1, *_ = box(cell)
                c.create_rectangle(X0 + 3, Y0 + 3, X1 - 3, Y1 - 3, fill="#888", stipple="gray25", outline="", tags="dyn")
        for cell in k.black:
            X0, Y0, X1, Y1, *_ = box(cell)
            c.create_rectangle(X0 + 4, Y0 + 4, X1 - 4, Y1 - 4, outline="#e5484d", width=2, tags="dyn")
        if self.show["records"].get():
            for cell in planner.records:
                X0, Y0, X1, Y1, *_ = box(cell)
                r = cell_px * 0.12
                Xc, Yc = (X0 + X1) / 2, (Y0 + Y1) / 2
                c.create_oval(Xc - r, Yc - r, Xc + r, Yc + r, fill="#ffd43b", outline="#b8860b", tags="dyn")
        if self.show["map"].get():
            for (x, y, d), val in k.walls.items():
                if not val:
                    continue
                tx, ty = frame.cell_to_true((x, y))
                c.create_line(*v.edge(tx, ty, frame.dir_to_true(d)), fill="#1f6feb", width=3, tags="dyn")
        if self.show["counts"].get():
            fs = max(7, min(11, int(cell_px * 0.06)))
            for cell, n in k.counts.items():
                X0, Y0, X1, Y1, *_ = box(cell)
                c.create_text(X0 + 4, Y0 + 2, text=str(n), anchor="nw", fill="#555", font=("Consolas", fs), tags="dyn")


# ====================================================================== 実機 LiDAR
class LiveTab(ttk.Frame):
    VIEW_M = 0.75     # 表示する範囲(中心から ±m)

    def __init__(self, master, app):
        super().__init__(master)
        self.app = app
        self.canvas = tk.Canvas(self, bg="#101418", highlightthickness=0)
        self.canvas.pack(side="left", fill="both", expand=True)
        p = ttk.Frame(self, padding=8)
        p.pack(side="right", fill="y")
        ttk.Label(p, text="実機 T-mini Plus", font=FONT_B).pack(anchor="w")
        f = ttk.Frame(p)
        f.pack(fill="x", pady=2)
        ttk.Label(f, text="ポート").pack(side="left")
        self.port = tk.StringVar(value="COM11")
        ttk.Entry(f, textvariable=self.port, width=8).pack(side="left")
        self.btn = ttk.Button(f, text="接続", command=self.toggle)
        self.btn.pack(side="left", padx=4)
        f = ttk.Frame(p)
        f.pack(fill="x", pady=2)
        ttk.Label(f, text="正面のずれ°").pack(side="left")
        self.offset = tk.DoubleVar(value=0.0)
        ttk.Spinbox(f, from_=-180, to=180, increment=90, width=6, textvariable=self.offset).pack(side="left")
        self.cw = tk.BooleanVar(value=True)
        ttk.Checkbutton(p, text="センサー角は時計回り(YDLIDAR 標準)", variable=self.cw).pack(anchor="w")
        ttk.Button(p, text="今いる所をマス中心にする", command=self.recenter).pack(fill="x", pady=(8, 2))
        ttk.Label(p, text="LiDAR を 30cm マスの中心に置くと、4辺の壁の判定と\n"
                          "マス中心からのずれ(位置・向き)を表示します。\n"
                          "赤=壁 緑=通路 灰=判定できず", justify="left").pack(anchor="w", pady=6)
        self.stats = ttk.Label(p, text="未接続", justify="left", font=("Consolas", 9))
        self.stats.pack(anchor="w", pady=6)
        self.dev = None
        self.loc = Localizer(SimConfig().lidar)
        self.after(150, self.loop)

    def toggle(self):
        if self.dev:
            self.dev.stop()
            self.dev = None
            self.btn.config(text="接続")
            self.stats.config(text="切断しました")
            return
        try:
            ok, raw = TminiPlus.health(self.port.get())
            if not ok:
                messagebox.showwarning("LiDAR", f"ヘルス応答が異常です: {raw.hex(' ')}")
            self.dev = TminiPlus(self.port.get(), math.radians(self.offset.get()), self.cw.get())
            self.dev.start()
            self.btn.config(text="切断")
            self.recenter()
        except Exception as e:
            self.dev = None
            messagebox.showerror("LiDAR", f"{self.port.get()} を開けません。\nEaiLidarTest など他のソフトが使っていないか確認してください。\n\n{e}")

    def recenter(self):
        self.loc.reset()

    def destroy(self):
        if self.dev:
            self.dev.stop()
        super().destroy()

    def loop(self):
        self.after(120, self.loop)
        if not self.dev:
            return
        self.dev.angle_offset = math.radians(self.offset.get())
        self.dev.clockwise = self.cw.get()
        scan = self.dev.latest
        if self.dev.error:
            self.stats.config(text=f"エラー: {self.dev.error}")
            return
        if scan is None:
            self.stats.config(text="データ待ち…")
            return
        corr = self.loc.update_scan(scan, gain=0.5)
        pts, sens = self.loc.last_pts, self.loc.last_sensors
        cell = self.loc.cell()
        obs = detect_walls(pts, sens, cell, len(scan.ranges)) if len(pts) else {}
        self.draw(pts, cell, obs)
        px, py, th = self.loc.pose
        n_ok = int(np.isfinite(scan.ranges).sum())
        lines = [f"回転 {scan.freq or 0:.1f} Hz  点 {n_ok}/{len(scan.ranges)}",
                 f"マス {cell}",
                 f"中心からのずれ x {100 * (px - cell[0] * TILE):+5.1f} cm",
                 f"               y {100 * (py - cell[1] * TILE):+5.1f} cm",
                 f"向きのずれ {math.degrees(th - math.pi / 2):+5.1f}°",
                 f"直線 {corr.n_lines} (縦 {corr.nx} 横 {corr.ny})", ""]
        for d in range(4):
            o = obs.get(d)
            if o:
                name = {"wall": "壁", "open": "通路", "unknown": "?"}[o.state]
                lines.append(f"{'前右後左'[d]} {name:3} 当たり{o.hits:3d} 素通り{o.passes:3d}")
        st = self.dev.stats
        lines.append(f"\n受信 {st['packets']} パケット  破損 {st['bad']}")
        self.stats.config(text="\n".join(lines))

    def draw(self, pts, cell, obs):
        c = self.canvas
        c.delete("all")
        W, H = c.winfo_width(), c.winfo_height()
        s = min(W, H) / (2 * self.VIEW_M)
        cx0, cy0 = cell[0] * TILE, cell[1] * TILE

        def xy(x, y):
            return W / 2 + (x - cx0) * s, H / 2 - (y - cy0) * s
        for k in range(-4, 5):
            g = (k + 0.5) * TILE
            c.create_line(*xy(cx0 + g, cy0 - 2), *xy(cx0 + g, cy0 + 2), fill="#26313b")
            c.create_line(*xy(cx0 - 2, cy0 + g), *xy(cx0 + 2, cy0 + g), fill="#26313b")
        colors = {"wall": "#ff5c5c", "open": "#3fd17a", "unknown": "#777"}
        for d, o in obs.items():
            x0, y0 = cx0 + DX[d] * TILE / 2, cy0 + DY[d] * TILE / 2
            ax, ay = -DY[d] * TILE / 2, DX[d] * TILE / 2
            c.create_line(*xy(x0 - ax, y0 - ay), *xy(x0 + ax, y0 + ay), fill=colors[o.state], width=5)
        for x, y in pts:
            X, Y = xy(x, y)
            c.create_rectangle(X - 1, Y - 1, X + 1, Y + 1, outline="", fill="#ffd166")
        px, py, th = self.loc.pose
        X, Y = xy(px, py)
        c.create_oval(X - 6, Y - 6, X + 6, Y + 6, outline="#4dabf7", width=2)
        c.create_line(X, Y, X + 24 * math.cos(th), Y - 24 * math.sin(th), fill="#4dabf7", width=2, arrow="last")
        c.create_text(10, 10, anchor="nw", fill="#aaa", font=FONT,
                      text="上 = センサー正面(地図の北)  格子 = 30cm  範囲 ±75cm")


# ====================================================================== アプリ
def _dpi_aware():
    """高DPI画面でぼやけないようにする(Windows)。"""
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass


class App(tk.Tk):
    def __init__(self):
        _dpi_aware()
        super().__init__()
        self.title("RCJ Rescue Maze シミュレーター")
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        self.geometry(f"{int(sw * 0.9)}x{int(sh * 0.85)}+{int(sw * 0.05)}+{int(sh * 0.04)}")
        self.option_add("*Font", FONT)
        style = ttk.Style(self)
        style.configure(".", font=FONT)
        self.maze = preset("例: フローティングウォール")
        self.nb = ttk.Notebook(self)
        self.nb.pack(fill="both", expand=True)
        self.editor = EditorTab(self.nb, self)
        self.simtab = SimTab(self.nb, self)
        self.live = LiveTab(self.nb, self)
        self.nb.add(self.editor, text="  迷路エディター  ")
        self.nb.add(self.simtab, text="  シミュレーション  ")
        self.nb.add(self.live, text="  実機 LiDAR  ")
        self.nb.bind("<<NotebookTabChanged>>", self.on_tab)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

    def on_tab(self, _):
        if self.nb.index("current") == 1:
            self.simtab.reset()

    def set_maze(self, m):
        self.maze = m
        self.maze_changed()

    def maze_changed(self):
        self.editor.redraw()
        self.simtab.sim = self.simtab.grid = None

    def on_close(self):
        self.live.destroy()
        self.destroy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--shot", help="(テスト用) 指定秒後に画面を保存して終了: 例 --shot out.png")
    ap.add_argument("--tab", type=int, default=0)
    ap.add_argument("--run", type=float, default=0, help="(テスト用) シミュレーションを進める秒数")
    ap.add_argument("--maze", help="起動時に読み込む迷路 JSON")
    ap.add_argument("--connect", action="store_true", help="(テスト用) 実機 LiDAR タブで自動接続")
    a = ap.parse_args()
    app = App()
    if a.maze:
        app.maze = Maze.load(a.maze)
    if a.shot:
        def shoot():
            from PIL import ImageGrab
            app.update()
            x, y = app.winfo_rootx(), app.winfo_rooty()
            ImageGrab.grab(bbox=(x, y, x + app.winfo_width(), y + app.winfo_height())).save(a.shot)
            app.on_close()

        def prepare():
            app.nb.select(a.tab)
            app.update()
            if a.tab == 2 and a.connect:
                app.live.toggle()
                app.after(int(a.run * 1000) or 3000, shoot)
                return
            if a.tab == 1 and a.run:
                app.simtab.reset()
                s = app.simtab.sim
                while s.t < a.run and s.step():
                    pass
                app.simtab.redraw_all()
            app.after(800, shoot)
        app.after(500, prepare)
    app.mainloop()


if __name__ == "__main__":
    main()
