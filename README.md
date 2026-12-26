# RescueMaze（Eltanin / RCJ Rescue Maze）

新しい機体（STS3020 x4 + YDLIDAR T-mini Pro）用に書き直したプログラムです。

| フォルダ | 内容 |
| --- | --- |
| `teensy/` | メインのファームウェア（Teensy 4.1, PlatformIO） |
| `mapping/` | 地図と探索のライブラリ（`Desktop\Club\Mapping` から移した。障害物のタイル `isBlocked` と `knownWall()` を追加） |
| `unitv/` | UnitV（K210）のファームウェア（`Desktop\Club\UnitV` から移した。旋回中用の `mode t` を追加） |
| `tools/maze_sim/` | PC 用の迷路エディターと LiDAR シミュレーター（Python）。仮想迷路の中で LiDAR つきロボットを走らせ、探索の方式を比べる（`tools/maze_sim/README.md`） |

旧プログラム（`Software/teensy4_1`）の「前進が 300 mm より短い」「旋回が 90 度より少ない」「速度が全部 130 以上」は
旧モーター用の応急処置なので、引き継いでいません。

## 機体（前提）

| 部品 | 内容 | つなぎ方（**ピンは仮**。`teensy/src/Config.hpp`, `HardwareConfig.hpp`） |
| --- | --- | --- |
| マイコン | Teensy 4.1 | |
| 駆動 | Feetech STS3020 x4、直径 78 mm のタイヤを直付け | SCS/STS 用インターフェース回路（MAX3485・2SA1015 で送受信を自動で切り替え、3.3V）経由で Serial1（TX1 = 1 → TXD, RX1 = 0 ← RXD）, 1 Mbps。切り替えピンは使わない（`kServoLink = AutoDirection`）。ID 1 右前, 2 右後, 3 左後, 4 左前 |
| LiDAR | YDLIDAR T-mini Pro（機体中心の 50 mm 後ろ、高さ 110 mm） | Serial8（RX8 = 34, TX8 = 35）, 230400 bps |
| カラーセンサー | 浜松ホトニクス S9706（機体の前、中心から 80 mm） | Range 2, Gate 3, CK 4, Dout 5。床を照らす WS2812B x2 の DIN 40（色は `Config.hpp` の `kFloorLedColors`） |
| IMU | BNO055（IMUPLUS） | Wire1（なければ Wire） |
| カメラ | UnitV x2（右・左） | Serial3（右）, Serial5（左）, 115200 bps |
| キット | サーボ x2（右 22, 左 23）、各 6 個 | |
| その他 | LED 32、スタートボタン 37、予備ボタン 36, 33 | |

機体は 18 cm x 18 cm。ロードセルと上部の VL53 x12 はなくなりました。

## 動き方

### 座標
- x: 東が +、y: 北が +。スタートのタイルの中心が (0, 0) mm、1 タイル = 300 mm（地図のタイル座標 × 300 と同じ）
- 向き: 北 0 度・時計回り（東 90 度）。スタートしたときの向きを北とする
- LiDAR の角度: 機体の前 0 度・時計回り

### 自己位置推定（`teensy/src/core/Localization`）
- **向き** = BNO055 の yaw + オフセット。LiDAR が 1 周するたびに、点群が東西・南北に一番そろう角度を探して
  オフセットを直す（ジャイロのドリフトの補正）。走行中は少しずつ、止まっているときは全部直す。
- **位置** = 車輪のオドメトリ（4 輪のうち真ん中の 2 つの平均。坂では水平の分だけ）で進め、
  壁の面が格子線（タイルの境目 ± 壁の厚み 6 mm）に重なるようにずらして直す。地図を知らなくても直せる。
- LiDAR の点は、届いたときの位置・向き・**傾き**で世界座標にする（走りながら・坂の上でもゆがまない）。
  傾いているときに床や壁の上を見た点（高さ 30〜145 mm の外）は捨てる。
- **持ち手の映り込み**: 105〜120 度・240〜255 度あたりの 6〜9 cm の点は、
  100〜125 度・235〜260 度で 100 mm より近い点として捨てる（`kLidarIgnoreWindows`）。
- **スタート時・LoP 復帰時**: 止まって 2 周見て、±45 度の範囲で壁の角度を求め、一番近い東西南北へ回る。
  位置もタイルの中で ±150 mm の範囲で合わせる（`Robot::alignToWalls`）。

### 1 タイルごと（`teensy/src/app/Mission`）
1. 止まって LiDAR を 2 周ためる（このときも向き・位置を直す）
2. 今いるタイルと周りの壁を地図と比べ、食い違いが多ければ**地図のずれ**として座標を探し直す
3. 今いるタイルの 4 辺の壁（LiDAR）を地図に書き、次の 1 マスを決める。決め方は `Config.hpp` の `kExplorer` で選ぶ:
   - `Fornax`（今の設定）: note の記事「Fornax 迷路探索アルゴリズム解説」の方式（`FornaxExplorer`）。
     訪問回数が一番少ない隣へ、同じなら直進優先。行き止まりと、最短経路に使われないタイルを壁とみなす
   - `RightHand`: 右手法 + 一番近い未探索タイル（`Explorer`）。仮想迷路の比較では、こちらが 2〜6% 速い
4. 回って進む。**後ろのタイルが地図にあって行ったことがあり、黒・赤・障害物・坂でなければ、回らずに後退**する
   （カラーセンサーは前にしかないため）
5. 結果を地図に書く: 黒・赤 → `markBlack/markRed`、障害物で通れない → `markBlocked`、
   前に壁 → `setWall`、坂・階段 → `addSlope`、青 → 5 秒止まる、銀 → チェックポイント
6. 残り時間が「スタートまでのタイル数 × 3.5 秒 + 25 秒」より短くなるか、探索が終わったら帰る

### 前進（`Robot::drive`）
- タイルの中心線からの横ずれ（LiDAR で直した位置）に比例して目標の向きを傾け、ジャイロで向きを制御する。
- **障害物**: 出発前と、走り始め（次のタイルに入るまで）に LiDAR が 1 周するたび、通り道の横方向の空きを調べる。
  左右どちらかにあれば最大 48 mm 横にずれて通る。真ん中などで通れなければ戻って、次のタイルを「通れない」にする。
- **黒・赤タイル**: カラーセンサーが次のタイルに入ったところ（175〜300 mm）で黒・赤が続いたら、出発したタイルに戻る。
- **坂・階段**: 傾きが 8 度以上 150 ms 続いたら坂・階段モード。平らに戻るまで進み、
  高さ = Σ 進んだ距離 × sin(傾き) から **階の変化 = 高さ / 150 mm を四捨五入**（半分未満なら 0）、
  タイル数 = 進んだ水平距離から求める。階が変わらない段差（上ってすぐ下りる階段など）は、通ったタイルを普通のタイルとして書く。
  階段か坂かは、傾きの細かい揺れで決める。
- 着く直前の床の色の多数決で青・銀を決める。
- 動けなくなった（2 秒進まない）ときも戻る。

### 被災者
- 前進中・止まっているときは `mode a`、**旋回中は `mode t`**（found を出す範囲が広い）で UnitV に探させる。旋回中は 90 deg/s に落とす。
- `found` が来たら、カメラの位置から真横に LiDAR の点を探して、**どのタイルのどの辺の壁か**を決める。
  壁が 230 mm より遠い・その壁はもう識別した、なら無視する。そうでなければ止まって `mode b` で判定し、
  5 秒点滅してからキットを落とす（その側から。足りなければ反対側から）。
- 識別したあと、100 mm 動くか 25 度回るまで、そのカメラは `mode c` で休ませる。

### 地図のずれ・LoP（`teensy/src/core/Relocalization`）
- 周りのタイルの辺ごとに、LiDAR の「壁の面に当たった点」と「辺を通り抜けた光線」を数えて 壁 / 通路 / 不明 を決める。
- **ずれ**: 今いるタイルの辺で 1 つ以上、周りも含めて 3 以上（今いるタイルの辺は 2 と数える）食い違ったら、
  今の位置のまわり 2 タイルで、見えた辺と地図の壁が一番合うタイルを探す。決めきれなければ周りを最大 4 マス探索して見える壁を増やす。
- **LoP**: 最後のチェックポイントに置かれたとして壁にそろえたあと、行ったことのあるタイル全部 × 4 方向で探す
  （チェックポイントを見落として違う場所に置かれたときのため）。銀のタイルの上ならチェックポイントのタイルを優先する。

## ビルドとテスト

```powershell
cd teensy
pio run -e teensy41 -t upload        # 本番
pio run -e robot_test -t upload      # 1 タイル前進・旋回・壁の確認などを USB シリアルのコマンドで試す
```

サーボの ID を書き換える: `pio run -e servo_id -t upload`。サーボを 1 つだけつないで、つける場所の番号
（1 右前, 2 右後, 3 左後, 4 左前）をシリアルモニタで送ると、`kServoIds` の ID に書き換えて確かめる。
通信速度が 1 Mbps でないサーボも見つけて直す。

ハードウェアの確認用: `servo_test`（向き・オドメトリ）, `lidar_test`（受信・角度・持ち手）, `color_test`（しきい値）,
`imu_test`（軸の向き）, `unitv_test`（UnitV とのやりとり）, `kits_test`（キット・ボタン）。使い方は各ファイルの先頭。

PC でのテスト（Arduino を使わない部分: LiDAR の受信・自己位置推定・壁・障害物・座標の探し直し・坂・地図と探索）:

```powershell
powershell -ExecutionPolicy Bypass -File teensy\test_host\run_tests.ps1
```

仮想の迷路に LiDAR の光線を飛ばして点群を作り（雑音・持ち手の映り込みつき）、それで確かめています。
Visual Studio の C++ ツール（cl.exe）を使います。

UnitV: `cd unitv; pio run -t upload`（`unitv/README.md`）

## 実機で最初に確かめること・調整する値

**まだ実機では動かしていません**（Teensy・UnitV 向けのビルドと PC のテストまで）。次の値は仮なので、実機で確かめてください。

| 値（`teensy/src/Config.hpp`） | 確かめ方 |
| --- | --- |
| ピン番号・シリアルポート | 配線に合わせる（`Config.hpp`, `HardwareConfig.hpp`） |
| `kServoIds`, `kServoForwardSign` | `servo_id` で 1 つずつ ID を書く。`servo_test` の `1`〜`4`（前に進む向きか） |
| `kServoMaxSpeedSteps`（3000 step/s ≒ 180 mm/s） | STS3020 の最高速度。走行 170 mm/s・旋回 100 deg/s はこの中に収まるようにしてある |
| `kEffectiveTrackWidthMm` | 旋回はジャイロで閉ループなので目安。旋回がゆっくりすぎ・速すぎなら直す |
| `kLidarAngleOffsetDeg`, `kLidarClockwise`, `kLidarDistanceShift` | `lidar_test` で前・右に箱を置いて確かめる |
| `kLidarIgnoreWindows`, `kLidarIgnoreNearMm` | `lidar_test` の「near」に出る持ち手の角度 |
| `kImuPitchFromRollAxis`, `kImuNoseUpSign` | `imu_test` で前を持ち上げて pitch が + になるか |
| `kBlackMaxBrightness` など色のしきい値 | `color_test` で白（`w`）を基準にして各色の値を見る。スタートのタイルは白として基準にする |
| `kTiltEnterDeg`, `kSlopeExitLookaheadMm`, `kStairsRoughnessDeg` | `robot_test` で坂・階段を通って `DRIVE slope finished ... rise= roughness=` を見る |
| `kCameraLateralMm`, `kVictimMaxWallDistanceMm` | カメラの取り付け位置 |
| `kLateralGainDegPerMm`, `kHeadingGain`, `kTurnGain` など | 走らせて、ふらつく・直りが遅いなら調整 |

その他の注意:
- T-mini Pro は開発マニュアルの通り「強度つき（1 点 3 バイト）」として読んでいます。違えば `YdlidarParser::setIntensityMode(false)`。
- 坂・階段の上では車輪が滑るとタイル数がずれます。登録済みの坂は地図の値を使い、着いたタイルで位置を合わせ直します。
- 旋回で機体の角が当たりそうなとき（障害物をよけて横にずれたまま止まったときなど）は、前後に最大 40 mm 動いて場所を空け、
  それでも狭ければゆっくり回ります。
