#pragma once

#include <cstddef>
#include <cstdint>

// UnitV の OV7740 カメラ。
// MaixPy の次の設定と同じ画像を作る:
//   sensor.reset(); sensor.set_pixformat(RGB565); sensor.set_framesize(QVGA);
//   sensor.set_windowing((224, 224))
// センサーは 320x240 を出力し、K210 の DVP がその左上 224x224 を取り込む
// （MaixPy も OV7740 ではセンサー側の切り出しをせず、DVP の画像サイズだけを 224x224 にしている）。
class Camera
{
public:
    static constexpr int kWidth = 224;
    static constexpr int kHeight = 224;

    // 失敗したら false。err に短い理由が入る。
    bool begin(char *err, size_t errLength);

    // 新しいフレームを1枚撮る（sensor.snapshot() 相当）。タイムアウトしたら false。
    // 次に snapshot() を呼ぶまで、バッファの中身は変わらない。
    bool snapshot(uint32_t timeoutMs = 300);

    // KPU 入力用の RGB888 プレーン画像 (R面, G面, B面 の順, 各 224x224)
    const uint8_t *aiBuffer() const { return _aiUncached; }

    // 画素を 8bit RGB で読む（MaixPy の img.get_pixel(x, y) と同じ値）。範囲チェックはしない。
    void getPixel(int x, int y, int &r, int &g, int &b) const
    {
        // DVP は 32bit ワードに2画素を入れ、左の画素を上位16bitに置くので、16bit単位では隣と入れ替わる
        const uint16_t v = _rgbUncached[(y * kWidth + x) ^ 1];
        r = ((v >> 11) * 255 + 15) / 31;
        g = (((v >> 5) & 0x3F) * 255 + 31) / 63;
        b = ((v & 0x1F) * 255 + 15) / 31;
    }

    uint16_t chipId() const { return _chipId; }

private:
    uint16_t _chipId = 0;
    uint8_t *_aiBuffer = nullptr;
    uint16_t *_rgbBuffer = nullptr;
    const uint8_t *_aiUncached = nullptr;
    const volatile uint16_t *_rgbUncached = nullptr;

    bool probe();
    bool writeRegisters();
};
