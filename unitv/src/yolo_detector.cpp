#include "yolo_detector.hpp"

#include "board.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace
{
constexpr int kInputSize = 224;
constexpr uint32_t kTimeoutUs = 1000000;

volatile bool g_kpuDone = false;

void onKpuDone(void *)
{
    g_kpuDone = true;
}

float sigmoid(float x)
{
    return 1.0f / (1.0f + expf(-x));
}

float overlap(float x1, float w1, float x2, float w2)
{
    const float left = std::max(x1 - w1 / 2, x2 - w2 / 2);
    const float right = std::min(x1 + w1 / 2, x2 + w2 / 2);
    return right - left;
}

// MaixPy の region_layer の出力は uint32 に入るので、負の座標は 0 になる（RISC-V の変換と同じ）
int toPixel(float v)
{
    return v <= 0.0f ? 0 : static_cast<int>(v);
}
} // namespace

bool YoloDetector::begin(const uint8_t *kmodel, const char *const *labels, int numClasses, const float *anchors,
                         int numAnchors, float threshold, float nmsValue, char *err, size_t errLength)
{
    _labels = labels;
    _numClasses = numClasses;
    _anchors = anchors;
    _numAnchors = numAnchors;
    _threshold = threshold;
    _nms = nmsValue;

    const kpu_kmodel_header_t *header = reinterpret_cast<const kpu_kmodel_header_t *>(kmodel);
    if (header->version != 3 || header->arch != 0)
    {
        snprintf(err, errLength, "not kmodel v3 (version=%u)", static_cast<unsigned>(header->version));
        return false;
    }
    if (kpu_load_kmodel(&_ctx, kmodel) != 0)
    {
        snprintf(err, errLength, "kpu_load_kmodel failed");
        return false;
    }

    // 出力は 7x7 x (アンカー数 * (5 + クラス数)) の float
    uint8_t *output = nullptr;
    size_t outputBytes = 0;
    if (kpu_get_output(&_ctx, 0, &output, &outputBytes) != 0)
    {
        snprintf(err, errLength, "kpu_get_output failed");
        return false;
    }
    const int channels = _numAnchors * (5 + _numClasses);
    const int cells = static_cast<int>(outputBytes / sizeof(float)) / channels;
    _layerW = kInputSize / 32;
    _layerH = kInputSize / 32;
    if (cells != _layerW * _layerH || outputBytes != static_cast<size_t>(cells * channels) * sizeof(float))
    {
        snprintf(err, errLength, "output size %u does not match %d classes", static_cast<unsigned>(outputBytes),
                 _numClasses);
        return false;
    }

    _numBoxes = _layerW * _layerH * _numAnchors;
    _boxes = static_cast<Box *>(std::malloc(sizeof(Box) * _numBoxes));
    _probs = static_cast<float *>(std::malloc(sizeof(float) * _numBoxes * (_numClasses + 1)));
    _order = static_cast<int *>(std::malloc(sizeof(int) * _numBoxes));
    if (_boxes == nullptr || _probs == nullptr || _order == nullptr)
    {
        snprintf(err, errLength, "yolo buffer alloc failed");
        return false;
    }
    return true;
}

const char *YoloDetector::label(int classId) const
{
    if (classId < 0 || classId >= _numClasses)
    {
        return "?";
    }
    return _labels[classId];
}

bool YoloDetector::run(const uint8_t *input, Detection *out, int maxOut, int &count, char *err, size_t errLength)
{
    count = 0;
    const uint64_t start = board::micros();
    g_kpuDone = false;
    if (kpu_run_kmodel(&_ctx, input, DMAC_CHANNEL5, onKpuDone, nullptr) != 0)
    {
        snprintf(err, errLength, "kpu_run_kmodel failed");
        return false;
    }
    while (!g_kpuDone)
    {
        if (board::micros() - start > kTimeoutUs)
        {
            snprintf(err, errLength, "kpu timeout");
            return false;
        }
    }

    uint8_t *output = nullptr;
    size_t outputBytes = 0;
    kpu_get_output(&_ctx, 0, &output, &outputBytes);
    decode(reinterpret_cast<float *>(output), out, maxOut, count);
    _lastRunUs = static_cast<uint32_t>(board::micros() - start);
    return true;
}

// MaixPy (sipeed_yolo2.c の region_layer) と同じ YOLOv2 の後処理
void YoloDetector::decode(float *output, Detection *out, int maxOut, int &count)
{
    const int wh = _layerW * _layerH;
    const int entries = 5 + _numClasses;
    const int probStride = _numClasses + 1;
    auto at = [&](int anchor, int entry, int cell) -> float & {
        return output[anchor * wh * entries + entry * wh + cell];
    };

    // x, y, 物体らしさ にシグモイド、クラスにソフトマックス
    for (int n = 0; n < _numAnchors; ++n)
    {
        for (int i = 0; i < wh; ++i)
        {
            at(n, 0, i) = sigmoid(at(n, 0, i));
            at(n, 1, i) = sigmoid(at(n, 1, i));
            at(n, 4, i) = sigmoid(at(n, 4, i));

            float largest = at(n, 5, i);
            for (int j = 1; j < _numClasses; ++j)
            {
                largest = std::max(largest, at(n, 5 + j, i));
            }
            float sum = 0.0f;
            for (int j = 0; j < _numClasses; ++j)
            {
                const float e = expf(at(n, 5 + j, i) - largest);
                at(n, 5 + j, i) = e;
                sum += e;
            }
            for (int j = 0; j < _numClasses; ++j)
            {
                at(n, 5 + j, i) /= sum;
            }
        }
    }

    // ボックスとクラスごとの確率
    for (int i = 0; i < wh; ++i)
    {
        const int row = i / _layerW;
        const int col = i % _layerW;
        for (int n = 0; n < _numAnchors; ++n)
        {
            const int index = n * wh + i;
            Box &b = _boxes[index];
            b.x = (col + at(n, 0, i)) / _layerW;
            b.y = (row + at(n, 1, i)) / _layerH;
            b.w = expf(at(n, 2, i)) * _anchors[2 * n] / _layerW;
            b.h = expf(at(n, 3, i)) * _anchors[2 * n + 1] / _layerH;

            const float scale = at(n, 4, i);
            float *probs = _probs + index * probStride;
            float maxProb = 0.0f;
            for (int j = 0; j < _numClasses; ++j)
            {
                const float prob = scale * at(n, 5 + j, i);
                probs[j] = prob > _threshold ? prob : 0.0f;
                maxProb = std::max(maxProb, prob);
            }
            probs[_numClasses] = maxProb;
        }
    }

    // クラスごとの NMS
    for (int i = 0; i < _numBoxes; ++i)
    {
        _order[i] = i;
    }
    for (int k = 0; k < _numClasses; ++k)
    {
        // 確率の高い順（同じ確率ならボックス番号順）
        std::sort(_order, _order + _numBoxes, [&](int a, int b) {
            const float pa = _probs[a * probStride + k];
            const float pb = _probs[b * probStride + k];
            return pa != pb ? pa > pb : a < b;
        });
        for (int i = 0; i < _numBoxes; ++i)
        {
            if (_probs[_order[i] * probStride + k] == 0.0f)
            {
                continue;
            }
            const Box &a = _boxes[_order[i]];
            for (int j = i + 1; j < _numBoxes; ++j)
            {
                const Box &b = _boxes[_order[j]];
                const float w = overlap(a.x, a.w, b.x, b.w);
                const float h = overlap(a.y, a.h, b.y, b.h);
                const float inter = (w < 0 || h < 0) ? 0.0f : w * h;
                const float uni = a.w * a.h + b.w * b.h - inter;
                if (inter / uni > _nms)
                {
                    _probs[_order[j] * probStride + k] = 0.0f;
                }
            }
        }
    }

    // 閾値を超えたものを出力（ボックスの番号順）
    for (int i = 0; i < _numBoxes && count < maxOut; ++i)
    {
        const float *probs = _probs + i * probStride;
        int best = 0;
        for (int j = 1; j < _numClasses; ++j)
        {
            if (probs[j] > probs[best])
            {
                best = j;
            }
        }
        const float prob = probs[best];
        if (prob <= _threshold)
        {
            continue;
        }
        const Box &b = _boxes[i];
        const float size = static_cast<float>(kInputSize);
        const int x1 = toPixel(b.x * size - b.w * size / 2);
        const int y1 = toPixel(b.y * size - b.h * size / 2);
        const int x2 = toPixel(b.x * size + b.w * size / 2);
        const int y2 = toPixel(b.y * size + b.h * size / 2);
        Detection &d = out[count++];
        d.x = x1;
        d.y = y1;
        d.w = x2 - x1;
        d.h = y2 - y1;
        d.classId = best;
        d.value = prob;
    }
}
