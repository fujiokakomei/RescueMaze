#pragma once

// ロボットの構成と調整値をここにまとめる。
// Arduino に依存しないので、PC のテスト（test_host/）からも include できる。
//
// 座標の決まり（Mapping ライブラリと同じ）
//   x: EAST が +、y: NORTH が +。スタートのタイルの中心が (0, 0) [mm]、1タイル = 300 mm
//   heading（向き）: NORTH を 0 度として時計回りが +（EAST = 90 度）。BNO055 の yaw と同じ向き
//   LiDAR の角度: 機体の前を 0 度として時計回りが +

#include <stdint.h>

namespace cfg
{

// =====================================================================
// ピン（仮の番号。配線が決まったら直す）
// =====================================================================

// ---- 駆動: STS3020 x4（シリアルバスサーボ）----
// サーボ（信号線 1 本の TTL）と Teensy のつなぎ方
enum class ServoLink : uint8_t
{
    // TX・RX を別々につなぎ、送受信の切り替えは回路がする（今の回路）。
    //   SCS/STS 用インターフェース回路（MAX485 → MAX3485、+5V → +3.3V）:
    //   TX1 (pin 1) → TXD（DI と、2SA1015 で DE・/RE を自動で切り替え）、RX1 (pin 0) ← RXD（RO）
    //   TXD が LOW の間だけ MAX3485 が信号線を LOW に引き、それ以外は受信（HIGH はサーボ側のプルアップ）
    AutoDirection,
    // TX・RX と、送受信を切り替えるピン（kServoDirPin → DE・/RE）
    DirectionPin,
    // 回路なしで TX1 (pin 1) 1 本で送受信（Teensy の SERIAL_HALF_DUPLEX）
    SingleWire
};
constexpr ServoLink kServoLink = ServoLink::AutoDirection;
constexpr int kServoDirPin = -1; // DirectionPin のときだけ使う
constexpr uint32_t kServoBaud = 1000000;

// ---- LiDAR: YDLIDAR T-mini Pro（Serial8: RX8 = 34, TX8 = 35）----
constexpr uint32_t kLidarBaud = 230400;
constexpr int kLidarMotorEnablePin = -1; // M_EN を Teensy でつなぐときだけ。-1 = 使わない

// ---- カラーセンサー: 浜松ホトニクス S9706（デジタル 12bit RGB）----
constexpr int kColorRangePin = 27;  // Range: HIGH = 高感度
constexpr int kColorGatePin = 25;   // Gate:  HIGH の間が積分時間
constexpr int kColorClockPin = 26;  // CK
constexpr int kColorDataPin = 24;   // Dout

// ---- 床を照らす LED: WS2812B（DIN を 1 本つなぐ。色と数は下の kFloorLedColors）----
constexpr int kFloorLedPin = 12;   // DIN（-1 = なし）

// ---- UnitV x2 ----（Serial3: 右, Serial5: 左。HardwareConfig.hpp）

// ---- BNO055 ---- Wire1 (SDA1 = 17, SCL1 = 16)。見つからなければ Wire (SDA = 18, SCL = 19)

// ---- レスキューキット（サーボ）と LED ----
constexpr int kRightKitServoPin = 23;
constexpr int kLeftKitServoPin = 22;
constexpr int kRightKitIdleAngle = 135;
constexpr int kRightKitDeployAngle = 180;
constexpr int kLeftKitIdleAngle = 45;
constexpr int kLeftKitDeployAngle = 0;
constexpr int kKitsPerSide = 4;
constexpr int kIndicatorLedPin = 3; // 被災者を見つけたときに点滅させる LED

// ---- ボタン ----
constexpr int kStartButtonPin = 7; // スタート / LoP の一時停止 / 再開
constexpr int kSpare1ButtonPin = 8;
constexpr int kSpare2ButtonPin = 9;

// =====================================================================
// 迷路
// =====================================================================
constexpr float kTileMm = 300.0f;
constexpr float kHalfTileMm = 150.0f;
// 壁の厚みの半分。壁の表面は格子線（タイルの境目）からこれだけ手前にある
constexpr float kWallHalfThicknessMm = 6.0f;
// 1階分の高さ
constexpr float kFloorHeightMm = 150.0f;

// =====================================================================
// 機体
// =====================================================================
constexpr float kRobotLengthMm = 180.0f;
constexpr float kRobotWidthMm = 180.0f;
constexpr float kRobotHalfLengthMm = kRobotLengthMm / 2.0f;
constexpr float kRobotHalfWidthMm = kRobotWidthMm / 2.0f;
// 超信地旋回で機体の角が描く円の半径（18cm 角の対角線の半分）
constexpr float kRobotTurnRadiusMm = 127.3f;

// ---- 車輪 ----
constexpr float kWheelDiameterMm = 78.0f;
constexpr int kServoStepsPerRev = 4096;
constexpr float kMmPerServoStep = kWheelDiameterMm * 3.14159265f / kServoStepsPerRev; // 約 0.0598 mm
// 左右の車輪の間隔（車輪の中心どうし）。旋回はジャイロで閉ループなので目安でよい
constexpr float kTrackWidthMm = 150.0f;
// 4輪スキッドステアは旋回で滑るので、旋回の計算には実際より広いトレッドを使う
constexpr float kEffectiveTrackWidthMm = 200.0f;

// STS3020 の ID と、前進するときの回転の向き（左右で取り付けが逆向きなので符号が逆）
//    [3]左前 ---- [0]右前
//       |           |
//    [2]左後 ---- [1]右後
constexpr uint8_t kServoIds[4] = {1, 2, 3, 4}; // 右前, 右後, 左後, 左前
constexpr int8_t kServoForwardSign[4] = {+1, +1, -1, -1};
// サーボに送る速度の上限 [step/s]（STS3020 の無負荷最高速度より少し下）
constexpr int kServoMaxSpeedSteps = 3000;
// サーボ内部の加速度（単位 100 step/s^2、0 = 制限なし）。加減速はこちらで計算するので大きめ
constexpr uint8_t kServoAcceleration = 0;

// ---- LiDAR の取り付け ----
constexpr float kLidarForwardMm = -50.0f; // 機体中心から前に（後ろ 50 mm なので -50）
constexpr float kLidarRightMm = 0.0f;
constexpr float kLidarHeightMm = 110.0f;  // 床から
// LiDAR の 0 度が機体の前からずれている角度（時計回り +）と、角度の増える向き
constexpr float kLidarAngleOffsetDeg = 0.0f;
constexpr bool kLidarClockwise = true;
// 距離 [mm] = (Si(3) << 8 | Si(2)) >> kLidarDistanceShift（T-mini Pro の開発マニュアルの式）
constexpr int kLidarDistanceShift = 2;
// 持ち手が映り込む範囲（機体前方を 0 度、時計回り）。この範囲で kLidarIgnoreNearMm より近い点は捨てる
struct AngleWindow
{
    float fromDeg;
    float toDeg;
};
constexpr AngleWindow kLidarIgnoreWindows[] = {{100.0f, 125.0f}, {235.0f, 260.0f}};
constexpr float kLidarIgnoreNearMm = 100.0f;
constexpr float kLidarMinRangeMm = 25.0f;
constexpr float kLidarMaxRangeMm = 3500.0f;
// 機体が傾いているとき、測った点の高さ（床から）がこの範囲の外なら捨てる（床や壁の上を見ている）
constexpr float kScanMinHeightMm = 30.0f;
constexpr float kScanMaxHeightMm = 145.0f;

// ---- カラーセンサーの位置と読み方 ----
constexpr float kColorSensorForwardMm = 80.0f; // 機体中心から前に
constexpr bool kColorHighRange = true;
constexpr uint32_t kColorIntegrationUs = 3000;

// ---- 床を照らす WS2812B の色 ----
// 1 行が LED 1 個（DIN に近いほうから）。並べた数が LED の数になる
// R, G, B はそれぞれ 0〜255（0 = 消灯、255 = いちばん明るい）
// 色や明るさを変えたら、color_test で白の基準（kDefaultWhite*）と床の色のしきい値を測り直す
struct LedColor
{
    uint8_t r;
    uint8_t g;
    uint8_t b;
};
constexpr LedColor kFloorLedColors[] = {
    {255, 255, 255},
    {255, 255, 255},
};
constexpr int kFloorLedCount = sizeof(kFloorLedColors) / sizeof(kFloorLedColors[0]);

// ---- カメラ（UnitV）----
constexpr float kCameraLateralMm = 80.0f; // 機体中心から左右に

// ---- BNO055 の取り付け ----
// 坂の判定に使う前後の傾き（機首上げ +）。gyro_test で前を持ち上げて増える軸を選ぶ
constexpr bool kImuPitchFromRollAxis = true;
constexpr float kImuNoseUpSign = -1.0f;

// =====================================================================
// 走行
// =====================================================================
constexpr uint32_t kControlPeriodUs = 10000; // 100 Hz

constexpr float kDriveSpeedMmS = 170.0f;     // 1タイル前進の最高速度
constexpr float kReverseSpeedMmS = 140.0f;
constexpr float kSlopeSpeedMmS = 150.0f;     // 坂・階段の上
constexpr float kCreepSpeedMmS = 50.0f;      // 位置の微調整
constexpr float kDriveAccelMmS2 = 450.0f;
constexpr float kDriveDecelMmS2 = 380.0f;
constexpr float kMinApproachSpeedMmS = 25.0f;
constexpr float kArriveToleranceMm = 4.0f;
constexpr float kFinalAdjustThresholdMm = 12.0f;

// タイルの中心線をまっすぐ走る制御
//   目標の向き = 進む方位 - atan 風に (横ずれ × kLateralGainDegPerMm)（±kMaxLateralCorrectionDeg）
//   角速度 = kHeadingGain × (目標の向き - 今の向き)
constexpr float kLateralGainDegPerMm = 0.35f;
constexpr float kMaxLateralCorrectionDeg = 18.0f;
constexpr float kHeadingGain = 5.0f;          // [1/s]
constexpr float kMaxSteerRateDps = 90.0f;

// 旋回
constexpr float kTurnRateDps = 100.0f; // 車輪の最高速度（約 180 mm/s）で回れる速さの少し下
constexpr float kTurnRateVictimScanDps = 90.0f; // 被災者を探しながら回るときの速さ（UnitV が見逃さない速さ）
constexpr float kTurnAccelDps2 = 600.0f;
constexpr float kTurnGain = 4.0f;               // [1/s]
constexpr float kTurnMinRateDps = 12.0f;
constexpr float kTurnToleranceDeg = 1.0f;
constexpr float kTurnSettledRateDps = 8.0f;

constexpr uint32_t kDriveTimeoutMs = 9000;
constexpr uint32_t kTurnTimeoutMs = 6000;
constexpr uint32_t kSlopeTimeoutMs = 20000;
constexpr uint32_t kSettleMs = 120;

// =====================================================================
// 自己位置推定（LiDAR + ジャイロ + オドメトリ）
// =====================================================================
// 1 周ごとの補正をどれだけ反映するか（走行中は振動しないよう小さく、止まっているときは全部）
constexpr float kHeadingCorrectionGainMoving = 0.35f;
constexpr float kPositionCorrectionGainMoving = 0.5f;
// 走行中に 1 周で補正する向きの上限（ジャイロの急な変化を LiDAR の誤推定で乱さない）
constexpr float kMaxHeadingCorrectionPerScanDeg = 3.0f;
// 向きの探索範囲（走行中）と、スタート・LoP 復帰時の範囲
constexpr float kHeadingSearchDeg = 8.0f;
constexpr float kAlignSearchDeg = 45.0f;
// 壁の点と格子線の距離がこれ以内なら位置合わせに使う
constexpr float kSnapGateMm = 60.0f;
constexpr float kSnapGateWideMm = 150.0f; // スタート・LoP 復帰時（タイルの中にいることだけ分かっている）
constexpr int kMinHeadingSupport = 60;    // 向きの推定に必要な点の数
constexpr int kMinAxisSupport = 15;       // 位置の推定に必要な点の数（x, y それぞれ）
constexpr float kAlignedEnoughDeg = 1.0f;

// 壁の判定（タイルの辺ごと）
constexpr float kEdgeSpanHalfMm = 105.0f; // 辺の真ん中のこの範囲だけを見る（角の柱を避ける）
constexpr float kEdgeHitToleranceMm = 30.0f;
constexpr float kEdgePassBeyondMm = 40.0f;
constexpr int kEdgeMinHits = 5;
constexpr int kEdgeMinPasses = 3;

// =====================================================================
// 障害物
// =====================================================================
constexpr float kObstacleSideMarginMm = 5.0f; // 機体と障害物・壁の間に空ける距離
constexpr float kObstacleInflateMm = 10.0f;   // 障害物の点を太らせる
constexpr int kObstacleMinPoints = 3;          // これ未満はノイズとみなす
constexpr float kMaxLateralShiftMm = 48.0f;    // 障害物をよけるときに中心線からずらせる最大
constexpr float kTurnClearanceMarginMm = 6.0f;
// 急な上り坂は、LiDAR の高さの面が次のタイルの中に見える（中心から 150 + 110 / tan(傾き) mm 先。25 度で 386 mm）。
// 横いっぱいの平らな面がこれより先にあれば、坂かもしれないので進んでみる（300 mm = 36 度の坂）
constexpr float kRampFaceMinMm = 300.0f;
// ここまで進んでも機体が傾いていなければ、坂ではなかった（前輪は 90 mm くらいで坂に乗る。
// 止まるまでに約 35 mm 進むので、機体の前端が kRampFaceMinMm に届く前に決める）
constexpr float kRampDecideMm = 160.0f;

// =====================================================================
// 坂・階段
// =====================================================================
constexpr float kTiltEnterDeg = 8.0f;      // これ以上の傾きが続いたら坂・階段に入った
constexpr uint32_t kTiltEnterMs = 150;
constexpr float kTiltExitDeg = 4.0f;       // これ未満が続いたら平らに戻った
constexpr uint32_t kFlatConfirmMs = 300;
// 傾いている間の、10 ms ごとの傾きの変化の平均がこれより大きければ階段（坂はなめらか）
constexpr float kStairsRoughnessDeg = 0.5f;
// 平らに戻ったときの位置から、次のタイルの中心を決めるときに足す距離
// （平らになるのは後輪が坂を降りたとき = 中心が坂の端より少し先）
constexpr float kSlopeExitLookaheadMm = 60.0f;

// =====================================================================
// 床の色（S9706）。白タイルの値を 1 としたときの比で判定する。color_test で値を見て決める
// =====================================================================
constexpr float kBlackMaxBrightness = 0.30f;  // (R+G+B) / 白
constexpr float kSilverMinBrightness = 1.35f;
constexpr float kBlueMinRatio = 1.40f;        // 青の割合 / 白での青の割合
constexpr float kRedMinRatio = 1.40f;
constexpr int kColorConfirmSamples = 3;       // 同じ色がこれだけ続いたら確定
// 白の基準（スタート時に測る。測れなかったときの値）
constexpr uint16_t kDefaultWhiteR = 1500;
constexpr uint16_t kDefaultWhiteG = 1800;
constexpr uint16_t kDefaultWhiteB = 1500;

// =====================================================================
// 被災者
// =====================================================================
// 機体中心から被災者のいる壁までがこれ以内のときだけ識別する
constexpr float kVictimMaxWallDistanceMm = 230.0f;
constexpr uint32_t kCameraReplyTimeoutMs = 5000;
constexpr uint32_t kVictimBlinkMs = 5000;      // 識別したことを LED の点滅で示す時間
// 識別した（またはしないと決めた）あと、カメラをまた使うまでに動く距離・回る角度
constexpr float kVictimRearmMoveMm = 100.0f;
constexpr float kVictimRearmTurnDeg = 25.0f;
constexpr int kMaxNotVictimRetries = 1;        // "-1"（被災者ではない）をもう一度確かめる回数

// =====================================================================
// 競技の進め方
// =====================================================================
constexpr uint32_t kRunTimeMs = 8UL * 60UL * 1000UL;
constexpr uint32_t kReturnMarginMs = 25000;
constexpr uint32_t kEstimatedMsPerTile = 3500;
constexpr uint32_t kBlueWaitMs = 5000;

// 探索のしかた（次の 1 マスの決め方）
//   RightHand: 右手法 + 隣に未探索がなければ一番近い未探索タイルへ最短経路（mapping/src/Explorer）
//   Fornax:    note の記事「Fornax 迷路探索アルゴリズム解説」の方式。訪問回数が一番少ない隣へ、同じなら直進優先。
//              行き止まりと、最短経路に使われないタイルを壁とみなす（mapping/src/FornaxExplorer）
// 仮想迷路 1000 個の比較（移動 1.8 秒・90 度回転 0.9 秒として）では、Fornax は RightHand より 2〜6% 長く、
// kFornaxShortcutWhenVisited = true にするとほぼ同じ（0.4〜1% 長い）だった
enum class ExplorerKind : uint8_t
{
    RightHand,
    Fornax
};
constexpr ExplorerKind kExplorer = ExplorerKind::Fornax;
// Fornax で、隣が全部行ったことのあるタイルなら、一番近い未探索タイルへ最短経路で向かう（記事にない追加）
constexpr bool kFornaxShortcutWhenVisited = false;

// 地図のずれ
constexpr int kDriftOwnMismatches = 1;   // 今いるタイルの壁の食い違いがこれ以上
constexpr int kDriftTotalMismatches = 3; // かつ周りも含めた食い違い（今いるタイルの辺は 2 と数える）がこれ以上ならずれたとみなす
constexpr int kRelocMaxExploreMoves = 4; // 座標が分からないときに周りを探索する最大のマス数
constexpr int kRelocMinMatches = 5;      // 採用する候補に必要な、一致した壁の数
constexpr int kRelocMargin = 3;          // 2番目の候補とのスコアの差がこれ以上なら採用
constexpr int kRelocDriftRadius = 2;     // ずれたときに探す範囲（タイル）

// デバッグ
constexpr bool kPrintMapEachStep = true;

} // namespace cfg
