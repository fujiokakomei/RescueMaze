#pragma once

#include <cstddef>
#include <cstdint>

extern "C" {
#include <kpu.h>
}

struct Detection
{
    // 224x224 画像上の矩形 [px]（MaixPy の obj.rect() と同じ）
    int x;
    int y;
    int w;
    int h;
    int classId;
    float value; // 信頼度 (MaixPy の obj.value())
};

// kmodel v3 の YOLOv2 モデル（MaixHub で学習したもの）を KPU で動かす。
// MaixPy の kpu.init_yolo2() / kpu.run_yolo2() と同じ後処理をする。
class YoloDetector
{
public:
    static constexpr int kMaxDetections = 16;

    // kmodel: ファームウェアに埋め込んだモデル。labels / anchors は MaixHub の main.py と同じもの。
    bool begin(const uint8_t *kmodel, const char *const *labels, int numClasses, const float *anchors, int numAnchors,
               float threshold, float nmsValue, char *err, size_t errLength);

    // input: RGB888 プレーンの 224x224 画像。検出結果を out に入れ、個数を count に返す。
    bool run(const uint8_t *input, Detection *out, int maxOut, int &count, char *err, size_t errLength);

    const char *label(int classId) const;
    // 直前の推論にかかった時間
    uint32_t lastRunUs() const { return _lastRunUs; }

private:
    struct Box
    {
        float x, y, w, h;
    };

    kpu_model_context_t _ctx = {};
    const char *const *_labels = nullptr;
    const float *_anchors = nullptr;
    int _numClasses = 0;
    int _numAnchors = 0;
    float _threshold = 0.5f;
    float _nms = 0.3f;
    int _layerW = 0;
    int _layerH = 0;
    int _numBoxes = 0;
    Box *_boxes = nullptr;
    float *_probs = nullptr; // [_numBoxes][_numClasses + 1]
    int *_order = nullptr;
    uint32_t _lastRunUs = 0;

    void decode(float *output, Detection *out, int maxOut, int &count);
};
