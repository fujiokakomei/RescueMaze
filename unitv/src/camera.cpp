#include "camera.hpp"

#include "board.hpp"

#include <cstdio>

extern "C" {
#include <dvp.h>
#include <fpioa.h>
#include <i2c.h>
#include <plic.h>
#include <sleep.h>
#include <sysctl.h>
}

namespace
{
// OV7740 の SCCB アドレス（7bit）とチップID (PIDH, PIDL)。
// レジスタの読み書きは K210 のハードウェア I2C2 (100kHz) で行う（MaixPy の既定と同じ）。
// DVP 内蔵の SCCB は UnitV では正しく読めなかった（ID が fef9 になる）ので使わない。
constexpr i2c_device_number_t kSccbI2c = I2C_DEVICE_2;
constexpr uint8_t kSccbAddress = 0x21;
constexpr uint32_t kSccbHz = 100000;
constexpr uint16_t kOv7740Id = 0x7742;
// MaixPy が OV7740 に使う XCLK
constexpr uint32_t kXclkHz = 22000000;

// カメラのピン（MaixPy の既定値と同じ）
constexpr int kPinSccbSda = 40;
constexpr int kPinSccbScl = 41;
constexpr int kPinRst = 42;
constexpr int kPinVsync = 43;
constexpr int kPinPwdn = 44;
constexpr int kPinHref = 45;
constexpr int kPinXclk = 46;
constexpr int kPinPclk = 47;

// OV7740 の初期化レジスタ。MaixPy (sipeed/MaixPy-v1) の omv/ov7740.c の default_regs と同じ値。
// 元のファイルは OpenMV のコードで、次のライセンス表示がある:
//   This file is part of the OpenMV project.
//   Copyright (c) 2013/2014 Ibrahim Abdelkader <i.abdalkader@gmail.com>
//   This work is licensed under the MIT license.
// 出力は YUV422、QVGA (0x31=0x50 -> 320, 0x32=0x78 -> 240)。
const uint8_t kDefaultRegs[][2] = {
    {0x47, 0x02}, {0x17, 0x27}, {0x04, 0x40}, {0x1B, 0x81}, {0x29, 0x17}, {0x5F, 0x03},
    {0x3A, 0x09}, {0x33, 0x44}, {0x68, 0x1A}, {0x14, 0x38}, {0x5F, 0x04}, {0x64, 0x00},
    {0x67, 0x90}, {0x27, 0x80}, {0x45, 0x41}, {0x4B, 0x40}, {0x36, 0x2f},
    {0x11, 0x00}, // 60fps
    {0x36, 0x3f}, {0x12, 0x00}, {0x17, 0x25}, {0x18, 0xa0}, {0x1a, 0xf0}, {0x31, 0x50},
    {0x32, 0x78}, {0x82, 0x3f}, {0x85, 0x08}, {0x86, 0x02}, {0x87, 0x01}, {0xd5, 0x10},
    {0x0d, 0x34}, {0x19, 0x03}, {0x2b, 0xf8}, {0x2c, 0x01}, {0x53, 0x00}, {0x89, 0x30},
    {0x8d, 0x30}, {0x8f, 0x85}, {0x93, 0x30}, {0x95, 0x85}, {0x99, 0x30}, {0x9b, 0x85},
    {0xac, 0x6E}, {0xbe, 0xff}, {0xbf, 0x00}, {0x38, 0x14}, {0xe9, 0x00}, {0x3D, 0x08},
    {0x3E, 0x80}, {0x3F, 0x40}, {0x40, 0x7F}, {0x41, 0x6A}, {0x42, 0x29}, {0x49, 0x64},
    {0x4A, 0xA1}, {0x4E, 0x13}, {0x4D, 0x50}, {0x44, 0x58}, {0x4C, 0x1A}, {0x4E, 0x14},
    {0x38, 0x11}, {0x84, 0x70},
};

volatile bool g_frameDone = false;

// MaixPy の sensor_irq と同じ: フレーム開始で（要求があれば）取り込みを始め、終了で完了フラグを立てる
int onDvpInterrupt(void *)
{
    if (dvp_get_interrupt(DVP_STS_FRAME_FINISH))
    {
        dvp_clear_interrupt(DVP_STS_FRAME_START | DVP_STS_FRAME_FINISH);
        g_frameDone = true;
    }
    else
    {
        if (!g_frameDone)
        {
            dvp_start_convert();
        }
        dvp_clear_interrupt(DVP_STS_FRAME_START);
    }
    return 0;
}

bool sccbWrite(uint8_t reg, uint8_t value)
{
    const uint8_t data[2] = {reg, value};
    const bool ok = i2c_send_data(kSccbI2c, data, sizeof(data)) == 0;
    usleep(100);
    return ok;
}

// SCCB はリピーテッドスタートを使わないので、レジスタ番号の書き込みと読み出しを別のやりとりにする
uint8_t sccbRead(uint8_t reg)
{
    uint8_t value = 0xFF;
    if (i2c_send_data(kSccbI2c, &reg, 1) != 0)
    {
        return 0xFF;
    }
    i2c_recv_data(kSccbI2c, nullptr, 0, &value, 1);
    return value;
}

uint16_t readChipId()
{
    return static_cast<uint16_t>((sccbRead(0x0A) << 8) | sccbRead(0x0B));
}

bool isValidId(uint16_t id)
{
    return id != 0x0000 && id != 0xFFFF;
}

// PWDN / RESET ピンを「動作中」のレベルにする。
// 通常は PWDN=Low, RESET=High（dvp_init 後の状態）。基板によって極性が違う場合に備えて切り替えられるようにしておく。
void setControlPins(bool pwdnHigh, bool resetHigh)
{
    // まずリセットをかける
    if (resetHigh)
    {
        dvp->cmos_cfg &= ~DVP_CMOS_RESET;
    }
    else
    {
        dvp->cmos_cfg |= DVP_CMOS_RESET;
    }
    if (pwdnHigh)
    {
        dvp->cmos_cfg |= DVP_CMOS_POWER_DOWN;
    }
    else
    {
        dvp->cmos_cfg &= ~DVP_CMOS_POWER_DOWN;
    }
    msleep(10);
    // リセット解除
    if (resetHigh)
    {
        dvp->cmos_cfg |= DVP_CMOS_RESET;
    }
    else
    {
        dvp->cmos_cfg &= ~DVP_CMOS_RESET;
    }
    msleep(30);
}
} // namespace

bool Camera::probe()
{
    // dvp_init() / dvp_set_xclk_rate() の中で PWDN=Low, RESET=High の状態になっている
    _chipId = readChipId();
    if (isValidId(_chipId))
    {
        return true;
    }
    // MaixPy と同様に、ほかの極性も試す
    const bool candidates[][2] = {{false, true}, {false, false}, {true, true}, {true, false}};
    for (const auto &c : candidates)
    {
        setControlPins(c[0], c[1]);
        _chipId = readChipId();
        if (isValidId(_chipId))
        {
            return true;
        }
    }
    return false;
}

bool Camera::writeRegisters()
{
    bool ok = true;
    // ソフトウェアリセット
    ok &= sccbWrite(0x12, 0x80);
    msleep(10);
    for (const auto &reg : kDefaultRegs)
    {
        ok &= sccbWrite(reg[0], reg[1]);
    }
    // set_framesize(QVGA)（MaixPy と同じく既定値と同じ値をもう一度書く）
    ok &= sccbWrite(0x31, 0x50);
    ok &= sccbWrite(0x32, 0x78);
    ok &= sccbWrite(0x82, 0x3F);
    // 書けたか確かめる（出力サイズのレジスタ）
    ok &= sccbRead(0x31) == 0x50 && sccbRead(0x32) == 0x78;
    return ok;
}

bool Camera::begin(char *err, size_t errLength)
{
    fpioa_set_function(kPinPclk, FUNC_CMOS_PCLK);
    fpioa_set_function(kPinXclk, FUNC_CMOS_XCLK);
    fpioa_set_function(kPinHref, FUNC_CMOS_HREF);
    fpioa_set_function(kPinPwdn, FUNC_CMOS_PWDN);
    fpioa_set_function(kPinVsync, FUNC_CMOS_VSYNC);
    fpioa_set_function(kPinRst, FUNC_CMOS_RST);
    fpioa_set_function(kPinSccbScl, FUNC_I2C2_SCLK);
    fpioa_set_function(kPinSccbSda, FUNC_I2C2_SDA);
    // DVP のデータピン (D0-D7) を有効にする
    sysctl_set_spi0_dvp_data(1);

    dvp_init(8);
    dvp_set_xclk_rate(kXclkHz);
    i2c_init(kSccbI2c, kSccbAddress, 7, kSccbHz);

    if (!probe())
    {
        snprintf(err, errLength, "camera not found (id=%04x)", _chipId);
        return false;
    }
    if (_chipId != kOv7740Id)
    {
        // 別のセンサーでも OV7740 の設定を書いてみる（多くは映らないので状態行で分かるようにする）
        printf("WARN: camera id=%04x (OV7740 is %04x)\n", _chipId, kOv7740Id);
    }

    if (!writeRegisters())
    {
        snprintf(err, errLength, "camera register write failed (id=%04x)", _chipId);
        return false;
    }

    // 画像バッファ（DMA で書かれるので 128byte 境界に置く）
    const size_t pixels = static_cast<size_t>(kWidth) * kHeight;
    _aiBuffer = static_cast<uint8_t *>(board::allocAligned(pixels * 3, 128));
    _rgbBuffer = static_cast<uint16_t *>(board::allocAligned(pixels * 2, 128));
    if (_aiBuffer == nullptr || _rgbBuffer == nullptr)
    {
        snprintf(err, errLength, "camera buffer alloc failed");
        return false;
    }
    _aiUncached = board::uncached(_aiBuffer);
    _rgbUncached = board::uncached(_rgbBuffer);

    // OV7740 は YUV422 を出すので、RGB565 が欲しくても DVP は YUV 入力として設定する（MaixPy と同じ）。
    // DVP が表示用 RGB565 と KPU 用 RGB888 プレーンの両方に変換して書き込む。
    dvp_set_image_format(DVP_CFG_YUV_FORMAT);
    dvp_disable_burst();
    dvp_disable_auto();
    dvp_set_output_enable(DVP_OUTPUT_AI, 1);
    dvp_set_output_enable(DVP_OUTPUT_DISPLAY, 1);
    dvp_set_image_size(kWidth, kHeight);
    dvp_set_ai_addr(static_cast<uint32_t>(reinterpret_cast<uintptr_t>(_aiBuffer)),
                    static_cast<uint32_t>(reinterpret_cast<uintptr_t>(_aiBuffer + pixels)),
                    static_cast<uint32_t>(reinterpret_cast<uintptr_t>(_aiBuffer + pixels * 2)));
    dvp_set_display_addr(static_cast<uint32_t>(reinterpret_cast<uintptr_t>(_rgbBuffer)));

    dvp_config_interrupt(DVP_CFG_START_INT_ENABLE | DVP_CFG_FINISH_INT_ENABLE, 0);
    plic_set_priority(IRQN_DVP_INTERRUPT, 2);
    plic_irq_register(IRQN_DVP_INTERRUPT, onDvpInterrupt, nullptr);
    dvp_clear_interrupt(DVP_STS_FRAME_START | DVP_STS_FRAME_FINISH);
    g_frameDone = false;
    dvp_config_interrupt(DVP_CFG_START_INT_ENABLE | DVP_CFG_FINISH_INT_ENABLE, 1);
    plic_irq_enable(IRQN_DVP_INTERRUPT);

    // 最初の1枚が撮れるか確認する
    if (!snapshot(1000))
    {
        snprintf(err, errLength, "camera no frame (id=%04x)", _chipId);
        return false;
    }
    return true;
}

bool Camera::snapshot(uint32_t timeoutMs)
{
    g_frameDone = false;
    const uint64_t start = board::micros();
    while (!g_frameDone)
    {
        if (board::micros() - start > static_cast<uint64_t>(timeoutMs) * 1000ULL)
        {
            return false;
        }
    }
    return true;
}
