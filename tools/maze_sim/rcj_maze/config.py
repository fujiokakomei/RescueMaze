"""寸法・センサー・制御の定数。単位はメートル・秒・ラジアン。"""
from dataclasses import dataclass, field
import math

TILE = 0.30          # タイル1辺 (RCJ Rescue Maze)
WALL_T = 0.012       # 壁の厚み (壁はタイル境界線の中心に立つ)


@dataclass
class LidarConfig:
    """YDLIDAR T-mini Plus を実測(COM11, 2026-12-22)に合わせた値。"""
    freq: float = 6.0            # 回転数 [Hz] (実測 6.0〜6.2)
    sample_rate: float = 4000.0  # [点/秒] (実測 4.07k → 1周約667点)
    range_min: float = 0.03
    range_max: float = 12.0
    sigma_abs: float = 0.002     # 距離ノイズ (静止時の実測標準偏差 1.9mm)
    sigma_rel: float = 0.002
    dropout: float = 0.06        # 無効点の割合 (実測では周囲込みで約1割)
    grazing_dropout: float = 0.5 # 壁をかすめる角度で増える欠測
    mount_x: float = 0.0         # ロボット中心からの取り付け位置 [m] (前方+)
    mount_y: float = 0.0
    mount_yaw: float = 0.0       # 取り付け向き [rad] (CCW+)


@dataclass
class RobotConfig:
    radius: float = 0.09         # 衝突判定用の半径
    v_max: float = 0.20          # 直進の最高速度 [m/s]
    w_max: float = 2.0           # 旋回の最高角速度 [rad/s]
    accel: float = 0.6           # [m/s^2]
    # オドメトリ(エンコーダー+IMU)の誤差
    odo_scale_sigma: float = 0.03   # 走行距離の倍率誤差(走行ごと一定)
    odo_noise: float = 0.002        # [m/√m]
    gyro_drift: float = 0.01        # [rad/s] ジャイロのバイアス
    slip_noise: float = 0.02        # 実際の動きの揺らぎ(指令に対する)


@dataclass
class ControlConfig:
    turn_tol: float = math.radians(2.0)
    pos_tol: float = 0.012
    k_turn: float = 4.0
    k_heading: float = 3.0
    k_lateral: float = 6.0
    scan_wait: int = 2           # 停止してから使うスキャン数
    corr_gain_moving: float = 0.4
    corr_gain_stopped: float = 0.9


@dataclass
class SimConfig:
    dt: float = 0.02
    lidar: LidarConfig = field(default_factory=LidarConfig)
    robot: RobotConfig = field(default_factory=RobotConfig)
    control: ControlConfig = field(default_factory=ControlConfig)
    seed: int = 0
