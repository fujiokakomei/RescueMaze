#pragma once

#include <cstddef>
#include <cstdint>

// Teensy との UART 通信（UnitV の HY2.0-4P / Grove ポート, 115200bps 8N1）。
// 受信は割り込みでリングバッファに貯め、改行ごとに1行として取り出す。
//
// 送信する行:
//   通常の応答     "found", "0" / "1" / "2" / "-1"
//   状態行         "S ..."（Teensy 側では print されるだけで、通常の応答とは区別される）
class UartLink
{
public:
    // UnitV のピン: 34 = RX, 35 = TX
    void begin(int rxPin = 34, int txPin = 35, uint32_t baud = 115200);

    // 届いた行を1つ取り出す（前後の空白・CR は除く）。行がなければ false。
    bool readLine(char *out, size_t outLength);

    // 1行送る（改行は自動で付ける）
    void sendLine(const char *text);

    // 状態行 "S <text>" を送る。USB のデバッグ出力にも出す。
    void status(const char *format, ...) __attribute__((format(printf, 2, 3)));

private:
    static constexpr size_t kRxBufferSize = 1024;
    static constexpr size_t kLineMax = 128;

    volatile uint8_t _rx[kRxBufferSize] = {};
    volatile size_t _rxHead = 0; // 割り込みが書く位置
    volatile size_t _rxTail = 0; // 読む位置

    char _line[kLineMax + 1] = {};
    size_t _lineLength = 0;
    bool _lineOverflow = false;

    static int onReceive(void *ctx);
};
