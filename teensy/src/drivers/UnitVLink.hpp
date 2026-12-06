#pragma once

#include <Arduino.h>

namespace unitv
{
// UnitV との UART 通信。
//   Teensy → UnitV: "mode a"（前進中: 物体を探す）, "mode t"（旋回中: 探す範囲を広げる）,
//                   "mode b"（見つけた物体を判定）, "mode c"（待機）
//   UnitV → Teensy: "found", "0" / "1" / "2" / "-1"（キットの数。-1 は被災者ではない）
// UnitV は通常の応答に加えて、"S " で始まる状態行を 1秒ごとに送ってくる。
// 状態行はここで print して捨て、通常の応答だけを残す。
class UnitVLink
{
public:
    UnitVLink(HardwareSerialIMXRT& serial, const char* name) : _serial(serial), _name(name) {}

    // シリアルを開始し、受信バッファを増やす。
    void begin(uint32_t baud);
    // 届いた文字を読み、状態行を print、通常の行をキューに入れる。こまめに呼ぶ。
    void poll();
    // 通常の応答行が届いているか（中で poll() する）
    bool hasLine();
    // 通常の応答行を1つ取り出す。なければ空文字列。
    String takeLine();
    // 届いている通常の応答行をすべて捨てる（状態行はprintする）
    void clearLines();
    // コマンドを送る（"mode a" など。改行は自動で付ける）
    void send(const char* command);
    // 最後に状態行を受け取ってからの時間[ms]。一度も受け取っていなければ ULONG_MAX。
    unsigned long lastStatusAgeMs() const;

private:
    static constexpr size_t kLineMax = 128;
    static constexpr size_t kQueueSize = 4;
    static constexpr size_t kExtraRxBufferSize = 512;
    // 状態行がこれ以上途絶えたら警告する
    static constexpr unsigned long kStatusTimeoutMs = 3000;

    HardwareSerialIMXRT& _serial;
    const char* _name;
    uint8_t _extraRxBuffer[kExtraRxBufferSize];

    char _line[kLineMax + 1] = {0};
    size_t _lineLength = 0;
    bool _lineOverflow = false;

    char _queue[kQueueSize][kLineMax + 1] = {{0}};
    size_t _queueHead = 0;
    size_t _queueCount = 0;

    bool _hasStatus = false;
    unsigned long _lastStatusMs = 0;
    unsigned long _beginMs = 0;
    unsigned long _lastWarnMs = 0;

    void handleLine();
    void warnIfSilent();
};
} // namespace unitv
