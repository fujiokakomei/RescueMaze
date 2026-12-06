#pragma once

class Camera;

// ==================== Cognitive Target の読み取り ====================
// 値（5リングの合計）を読む。モードBから decide() で呼ぶ。
//
// 戻り値は「ロボットが投下するレスキューキット数」と同じ:
//     合計 0 (Unharmed) -> 0,  合計 1 (Stable) -> 1,  合計 2 (Harmed) -> 2
//     合計が 0/1/2 以外 / 読み取り失敗 -> -1   (victimではない: 識別してはいけない)
//
// 方針（YOLOのbboxには頼らない）
//   1. 開始点から外向きにレイを飛ばして外周を検出 -> 円フィットで中心と半径Rを求める
//      開始点: x = bboxの中心, y = 画像の中央（yはロボットを動かして合わせる前提）。bboxのw,hやyは使わない
//   2. リング k(0..4) の中央 r = (0.2k + 0.1) * R を全周サンプリング
//   3. 壁(白)で正規化した色を 黒/赤/黄/緑/青 に分類 -> リングごとに多数決
//   4. 5リングの値を合計。隣り合う同色リングも統合せず、5層それぞれを数える
//   5. 複数フレームで投票
namespace ct
{
struct Rect
{
    int x;
    int y;
    int w;
    int h;
};

// 1フレームから値(0/1/2)を返す。読めない/victimでない場合は -1。
// hint はモードAで found を出したときの YOLO の bbox。外周検出の開始点は
//     x = bboxの中心 (x+w/2) ... xは動かせないのでbboxから取る
//     y = 画像の中央 (H/2)   ... ロボットを動かして合わせてある前提なのでbboxのyは使わない
// hint が nullptr のときは x も画像中央を使う。
int readOnce(const Camera &camera, const Rect *hint);

// 最大 nFrames 枚撮って読み、minAgree 枚以上一致した値(0/1/2)を返す。
// 既定(minAgree=1)では、1フレームでも読み取れたらその値を返す。読み取れなければ -1。
// 撮影に失敗したら cameraError を true にして -1 を返す。
int decide(Camera &camera, const Rect *hint, bool &cameraError, int nFrames = 5, int minAgree = 1);
} // namespace ct
