#pragma once

// 坂・階段を通ったときに、どれだけ上った（下った）かをオドメトリと傾きから測る（Arduino に依存しない）。
//
//   高さ   = Σ 前進距離 × sin(傾き)
//   坂に入った: |傾き| >= kTiltEnterDeg が kTiltEnterMs 続いた
//   抜けた    : |傾き| <  kTiltExitDeg が kFlatConfirmMs かつ kFlatConfirmMm 続いた
//   階の移動  : 高さ / 1 階の高さ（kFloorHeightMm）を四捨五入。半分未満なら移動しない
//               （すぐに降りる小さな階段・バンプは、上って下りるので 0 になる）
//   種類      : 傾きが細かく揺れていれば階段（1 回ごとの傾きの変化の平均 = roughness）。
//               坂は出入りでゆっくり変わるだけなので小さい

#include <math.h>
#include <stdint.h>

#include "../Config.hpp"
#include "MazeTypes.hpp"

namespace slope
{

class SlopeTracker
{
public:
    void reset()
    {
        state_ = State::Flat;
        rise_ = 0.0f;
        lastFlatRise_ = 0.0f;
        startRise_ = 0.0f;
        endRise_ = 0.0f;
        candidate_ = false;
        flatTiming_ = false;
        samples_ = 0;
        roughnessSum_ = 0.0f;
        hasLastPitch_ = false;
        maxAbsPitch_ = 0.0f;
    }

    void update(float forwardMm, float pitchDeg, uint32_t nowMs)
    {
        rise_ += forwardMm * sinf(pitchDeg * 3.14159265f / 180.0f);
        const float absPitch = pitchDeg < 0.0f ? -pitchDeg : pitchDeg;

        switch (state_)
        {
        case State::Flat:
            if (absPitch < cfg::kTiltExitDeg)
            {
                lastFlatRise_ = rise_;
            }
            if (absPitch >= cfg::kTiltEnterDeg)
            {
                if (!candidate_)
                {
                    candidate_ = true;
                    candidateSinceMs_ = nowMs;
                }
                if (nowMs - candidateSinceMs_ >= cfg::kTiltEnterMs)
                {
                    state_ = State::Tilted;
                    startRise_ = lastFlatRise_;
                    flatTiming_ = false;
                }
            }
            else
            {
                candidate_ = false;
            }
            break;

        case State::Tilted:
            addStat(pitchDeg, absPitch);
            if (absPitch < cfg::kTiltExitDeg)
            {
                if (!flatTiming_)
                {
                    flatTiming_ = true;
                    flatSinceMs_ = nowMs;
                    flatDistance_ = 0.0f;
                    flatStartRise_ = rise_;
                }
                flatDistance_ += forwardMm < 0.0f ? -forwardMm : forwardMm;
                if (nowMs - flatSinceMs_ >= cfg::kFlatConfirmMs && flatDistance_ >= kFlatConfirmMm)
                {
                    state_ = State::Finished;
                    endRise_ = flatStartRise_;
                }
            }
            else
            {
                flatTiming_ = false;
            }
            break;

        case State::Finished:
            break;
        }
    }

    bool entered() const { return state_ != State::Flat; }   // 坂・階段に入った
    bool finished() const { return state_ == State::Finished; }
    // 坂に入ってから抜けるまでの高さ [mm]（上り +）。途中なら今までの分
    float rise() const { return (state_ == State::Finished ? endRise_ : rise_) - startRise_; }
    int floorChange() const
    {
        const float floors = rise() / cfg::kFloorHeightMm;
        if (floors > -0.5f && floors < 0.5f)
        {
            return 0;
        }
        return static_cast<int>(lroundf(floors));
    }
    // 傾いている間の、1 回（update）ごとの傾きの変化の平均 [deg]
    float roughnessDeg() const { return samples_ > 0 ? roughnessSum_ / samples_ : 0.0f; }
    float maxAbsPitchDeg() const { return maxAbsPitch_; }
    rcj_maze::SlopeKind kind() const
    {
        return roughnessDeg() > cfg::kStairsRoughnessDeg ? rcj_maze::SlopeKind::Stairs : rcj_maze::SlopeKind::Ramp;
    }

private:
    static constexpr float kFlatConfirmMm = 80.0f;

    enum class State : uint8_t
    {
        Flat,
        Tilted,
        Finished
    };

    void addStat(float pitch, float a)
    {
        // 坂・階段の上にいる間（平らに戻りかけのところは除く）
        if (a >= cfg::kTiltExitDeg)
        {
            if (hasLastPitch_)
            {
                const float d = pitch - lastPitch_;
                roughnessSum_ += d < 0.0f ? -d : d;
                samples_++;
            }
            lastPitch_ = pitch;
            hasLastPitch_ = true;
        }
        else
        {
            hasLastPitch_ = false;
        }
        if (a > maxAbsPitch_)
        {
            maxAbsPitch_ = a;
        }
    }

    State state_ = State::Flat;
    float rise_ = 0.0f;
    float lastFlatRise_ = 0.0f;
    float startRise_ = 0.0f;
    float endRise_ = 0.0f;
    float flatStartRise_ = 0.0f;
    bool candidate_ = false;
    uint32_t candidateSinceMs_ = 0;
    bool flatTiming_ = false;
    uint32_t flatSinceMs_ = 0;
    float flatDistance_ = 0.0f;
    int samples_ = 0;
    float roughnessSum_ = 0.0f;
    float lastPitch_ = 0.0f;
    bool hasLastPitch_ = false;
    float maxAbsPitch_ = 0.0f;
};

} // namespace slope
