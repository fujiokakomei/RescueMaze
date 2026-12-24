#pragma once

#include <cstdint>

// models.S で埋め込んだモデル
extern "C" {
extern const uint8_t g_model1_kmodel[];
extern const uint8_t g_model2_kmodel[];
}

namespace models
{
// モデル1: モードAで物体を探す（MaixHub model-291041）
constexpr int kModel1Classes = 2;
constexpr const char *kModel1Labels[kModel1Classes] = {"ct", "letter"};
constexpr float kModel1Anchors[] = {3.09f, 3.06f, 2.81f, 2.66f, 2.38f, 2.31f, 2.59f, 1.69f, 2.59f, 0.97f};

// モデル2: モードBで文字を読む（models_remake で学習。アンカーはこの kmodel 専用）
// Unharmed: "2" (deploy 0)
// Stable:   "3" (deploy 1)
// Harmed:   "1" (deploy 2)
constexpr int kModel2Classes = 3;
constexpr const char *kModel2Labels[kModel2Classes] = {"3", "1", "2"};
constexpr float kModel2Anchors[] = {1.0938f, 1.0625f, 1.6875f, 1.6875f, 2.4062f, 2.3125f, 3.4062f, 3.4062f, 4.9375f, 4.8750f};

constexpr int kNumAnchors = 5;
// kpu.init_yolo2(task, 0.5, 0.3, 5, anchors) と同じ
constexpr float kThreshold = 0.5f;
constexpr float kNmsValue = 0.3f;
} // namespace models
