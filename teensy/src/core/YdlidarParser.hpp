#pragma once

// YDLIDAR T-mini Plus のスキャンデータを 1 バイトずつ受け取って点にする（Arduino に依存しない）。
//
// パケット（T-mini Plus 開発マニュアル。強度つき = 1 点 3 バイト）
//   PH(2) = AA 55, CT(1), LSN(1) = 点の数, FSA(2), LSA(2), CS(2), Si(3 x LSN)
//   CT の bit0 = 1 : 1 周の始まりのパケット
//   角度 [deg] = (FSA >> 1) / 64。i 番目の点は FSA と LSA の間を等分した角度
//   距離 [mm]  = ((Si(3) << 8) | Si(2)) >> 2、強度 = Si(1)
//   CS = PH ^ FSA ^ LSA ^ (CT | LSN << 8) ^ 各点の (Si(1)) ^ (Si(2) | Si(3) << 8)

#include <stdint.h>

namespace lidar
{

class YdlidarParser
{
public:
    // angleDeg: LiDAR 自身の角度（時計回り）、rangeMm: 0 は無効な点
    using SampleCallback = void (*)(void *context, float angleDeg, float rangeMm, uint8_t intensity);
    using RevolutionCallback = void (*)(void *context);

    void setCallbacks(SampleCallback sample, RevolutionCallback revolution, void *context)
    {
        onSample_ = sample;
        onRevolution_ = revolution;
        context_ = context;
    }
    // true: 1 点 3 バイト（強度つき, T-mini Plus）/ false: 1 点 2 バイト
    void setIntensityMode(bool intensity) { intensity_ = intensity; }
    void setDistanceShift(int shift) { distanceShift_ = shift; }

    void push(uint8_t byte);
    void reset() { state_ = State::Header1; }

    uint32_t packets() const { return packets_; }
    uint32_t checksumErrors() const { return checksumErrors_; }
    uint32_t revolutions() const { return revolutions_; }

private:
    enum class State : uint8_t
    {
        Header1,
        Header2,
        Fixed,  // CT, LSN, FSA, LSA, CS（8 バイト）
        Samples
    };

    static constexpr int kMaxSamples = 128; // LSN は 1 バイトなので最大 255。T-mini Plus は 40 前後
    static constexpr int kMaxSampleBytes = kMaxSamples * 3;

    void finishPacket();

    State state_ = State::Header1;
    uint8_t fixed_[8] = {};
    int fixedIndex_ = 0;
    uint8_t samples_[kMaxSampleBytes] = {};
    int sampleBytes_ = 0;
    int sampleIndex_ = 0;
    bool intensity_ = true;
    int distanceShift_ = 2;

    SampleCallback onSample_ = nullptr;
    RevolutionCallback onRevolution_ = nullptr;
    void *context_ = nullptr;

    uint32_t packets_ = 0;
    uint32_t checksumErrors_ = 0;
    uint32_t revolutions_ = 0;
};

} // namespace lidar
